#include "imu_handler.h"

#include <math.h>
#include <string.h>

#include "cJSON.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hardware_config.h"
#include "nvs.h"
#include "ws_server.h"

static const char *TAG = "imu";

#define BNO055_CHIP_ID 0xA0
#define BNO055_REG_CHIP_ID 0x00
#define BNO055_REG_CALIB_STAT 0x35
#define BNO055_REG_UNIT_SEL 0x3B
#define BNO055_REG_OPR_MODE 0x3D
#define BNO055_REG_QUAT_DATA 0x20
#define BNO055_REG_ACC_OFFSET 0x55
#define BNO055_MODE_CONFIG 0x00
#define BNO055_MODE_NDOF 0x0C
#define BNO055_PROFILE_LEN 22

#define NVS_NS_IMU "imu_cal"
#define NVS_KEY_PROFILE "bno_prof"
#define NVS_KEY_UPRIGHT "upright_q"

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static SemaphoreHandle_t s_imu_mutex;
static imu_attitude_t s_attitude;
static imu_calibration_t s_calibration;
static bool s_available;

static float s_ref_w = 1.0f;
static float s_ref_x;
static float s_ref_y;
static float s_ref_z;
static bool s_upright_ref_set;

static uint8_t s_last_saved_cal;
static int64_t s_last_cal_save_us;

static esp_err_t bno_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev, buf, sizeof(buf), pdMS_TO_TICKS(100));
}

static esp_err_t bno_read(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, pdMS_TO_TICKS(100));
}

static esp_err_t bno_set_mode(uint8_t mode)
{
    esp_err_t err = bno_write(BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(25));
    err = bno_write(BNO055_REG_OPR_MODE, mode);
    vTaskDelay(pdMS_TO_TICKS(mode == BNO055_MODE_NDOF ? 700 : 25));
    return err;
}

static void parse_calib_stat(uint8_t raw, imu_calibration_t *out)
{
    out->mag = raw & 0x03;
    out->accel = (raw >> 2) & 0x03;
    out->gyro = (raw >> 4) & 0x03;
    out->sys = (raw >> 6) & 0x03;
    out->upright_ref_set = s_upright_ref_set;
    out->mag_cal_ok = out->mag >= IMU_MAG_CAL_MIN_STATUS;
}

static esp_err_t bno_read_calib_stat(imu_calibration_t *out)
{
    uint8_t raw = 0;
    esp_err_t err = bno_read(BNO055_REG_CALIB_STAT, &raw, 1);
    if (err == ESP_OK && out) {
        parse_calib_stat(raw, out);
    }
    return err;
}

static uint8_t calib_stat_score(const imu_calibration_t *cal)
{
    return (uint8_t)(cal->sys + cal->gyro + cal->accel + cal->mag);
}

static void quat_normalize(float *w, float *x, float *y, float *z)
{
    float norm = sqrtf((*w) * (*w) + (*x) * (*x) + (*y) * (*y) + (*z) * (*z));
    if (norm > 0.0f) {
        *w /= norm;
        *x /= norm;
        *y /= norm;
        *z /= norm;
    }
}

static void quat_conj(float w, float x, float y, float z, float *ow, float *ox, float *oy, float *oz)
{
    *ow = w;
    *ox = -x;
    *oy = -y;
    *oz = -z;
}

static void quat_mult(float aw, float ax, float ay, float az, float bw, float bx, float by, float bz, float *ow,
                      float *ox, float *oy, float *oz)
{
    *ow = aw * bw - ax * bx - ay * by - az * bz;
    *ox = aw * bx + ax * bw + ay * bz - az * by;
    *oy = aw * by - ax * bz + ay * bw + az * bx;
    *oz = aw * bz + ax * by - ay * bx + az * bw;
}

static void apply_upright_ref(float rw, float rx, float ry, float rz, float *qw, float *qx, float *qy, float *qz)
{
    if (!s_upright_ref_set) {
        return;
    }

    float cw, cx, cy, cz;
    quat_conj(s_ref_w, s_ref_x, s_ref_y, s_ref_z, &cw, &cx, &cy, &cz);
    quat_mult(cw, cx, cy, cz, rw, rx, ry, rz, qw, qx, qy, qz);
    quat_normalize(qw, qx, qy, qz);
}

static esp_err_t read_raw_quaternion(float *qw, float *qx, float *qy, float *qz)
{
    uint8_t raw[8];
    esp_err_t err = bno_read(BNO055_REG_QUAT_DATA, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    int16_t qw_i = (int16_t)(raw[1] << 8 | raw[0]);
    int16_t qx_i = (int16_t)(raw[3] << 8 | raw[2]);
    int16_t qy_i = (int16_t)(raw[5] << 8 | raw[4]);
    int16_t qz_i = (int16_t)(raw[7] << 8 | raw[6]);
    const float scale = 1.0f / 16384.0f;
    *qw = qw_i * scale;
    *qx = qx_i * scale;
    *qy = qy_i * scale;
    *qz = qz_i * scale;
    quat_normalize(qw, qx, qy, qz);
    return ESP_OK;
}

static void quat_to_euler(float w, float x, float y, float z, float *roll, float *pitch, float *yaw)
{
    float sinr_cosp = 2.0f * (w * x + y * z);
    float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    *roll = atan2f(sinr_cosp, cosr_cosp) * 180.0f / (float)M_PI;

    float sinp = 2.0f * (w * y - z * x);
    if (fabsf(sinp) >= 1.0f) {
        *pitch = copysignf(90.0f, sinp);
    } else {
        *pitch = asinf(sinp) * 180.0f / (float)M_PI;
    }

    float siny_cosp = 2.0f * (w * z + x * y);
    float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    *yaw = atan2f(siny_cosp, cosy_cosp) * 180.0f / (float)M_PI;
}

static imu_attitude_t attitude_from_quaternion(float qw, float qx, float qy, float qz)
{
    imu_attitude_t att = {0};
    quat_to_euler(qw, qx, qy, qz, &att.roll_deg, &att.pitch_deg, &att.yaw_deg);
    att.tilt_deg = sqrtf(att.roll_deg * att.roll_deg + att.pitch_deg * att.pitch_deg);
    att.quat_w = qw;
    att.quat_x = qx;
    att.quat_y = qy;
    att.quat_z = qz;
    att.valid = true;
    return att;
}

static esp_err_t bno_read_profile(uint8_t *profile)
{
    esp_err_t err = bno_set_mode(BNO055_MODE_CONFIG);
    if (err != ESP_OK) {
        return err;
    }
    err = bno_read(BNO055_REG_ACC_OFFSET, profile, BNO055_PROFILE_LEN);
    if (err != ESP_OK) {
        return err;
    }
    return bno_set_mode(BNO055_MODE_NDOF);
}

static esp_err_t bno_write_profile(const uint8_t *profile)
{
    esp_err_t err = bno_set_mode(BNO055_MODE_CONFIG);
    if (err != ESP_OK) {
        return err;
    }
    for (size_t i = 0; i < BNO055_PROFILE_LEN; i++) {
        err = bno_write((uint8_t)(BNO055_REG_ACC_OFFSET + i), profile[i]);
        if (err != ESP_OK) {
            bno_set_mode(BNO055_MODE_NDOF);
            return err;
        }
    }
    return bno_set_mode(BNO055_MODE_NDOF);
}

static esp_err_t nvs_load_profile(uint8_t *profile, bool *found)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS_IMU, NVS_READONLY, &h);
    if (err != ESP_OK) {
        *found = false;
        return err;
    }

    size_t len = BNO055_PROFILE_LEN;
    err = nvs_get_blob(h, NVS_KEY_PROFILE, profile, &len);
    nvs_close(h);
    *found = (err == ESP_OK && len == BNO055_PROFILE_LEN);
    return err;
}

static esp_err_t nvs_save_profile(const uint8_t *profile)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS_IMU, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, NVS_KEY_PROFILE, profile, BNO055_PROFILE_LEN);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

static esp_err_t nvs_load_upright_ref(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS_IMU, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_ERR_NOT_FOUND;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS open for upright load failed: %s", esp_err_to_name(err));
        return err;
    }

    float q[4];
    size_t len = sizeof(q);
    err = nvs_get_blob(h, NVS_KEY_UPRIGHT, q, &len);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_ERR_NOT_FOUND;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS upright blob read failed: %s", esp_err_to_name(err));
        return err;
    }
    if (len != sizeof(q)) {
        ESP_LOGW(TAG, "NVS upright blob size mismatch (%u)", (unsigned)len);
        return ESP_ERR_INVALID_SIZE;
    }

    float norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (norm < 0.5f) {
        ESP_LOGW(TAG, "NVS upright quaternion invalid (norm=%.3f)", norm);
        return ESP_ERR_INVALID_STATE;
    }

    s_ref_w = q[0];
    s_ref_x = q[1];
    s_ref_y = q[2];
    s_ref_z = q[3];
    quat_normalize(&s_ref_w, &s_ref_x, &s_ref_y, &s_ref_z);
    s_upright_ref_set = true;
    ESP_LOGI(TAG, "loaded upright reference from NVS (w=%.3f x=%.3f y=%.3f z=%.3f)", s_ref_w, s_ref_x, s_ref_y,
             s_ref_z);
    return ESP_OK;
}

static esp_err_t nvs_save_upright_ref(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS_IMU, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS open for upright save failed: %s", esp_err_to_name(err));
        return err;
    }

    float q[4] = {s_ref_w, s_ref_x, s_ref_y, s_ref_z};
    err = nvs_set_blob(h, NVS_KEY_UPRIGHT, q, sizeof(q));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS upright save failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Verify persistence with a read-back. */
    float check[4];
    size_t len = sizeof(check);
    err = nvs_open(NVS_NS_IMU, NVS_READONLY, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_get_blob(h, NVS_KEY_UPRIGHT, check, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(check) ||
        fabsf(check[0] - q[0]) > 1e-5f || fabsf(check[1] - q[1]) > 1e-5f || fabsf(check[2] - q[2]) > 1e-5f ||
        fabsf(check[3] - q[3]) > 1e-5f) {
        ESP_LOGE(TAG, "NVS upright verify failed");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "upright reference saved to NVS");
    return ESP_OK;
}

static esp_err_t imu_handler_save_bno_profile(void)
{
    uint8_t profile[BNO055_PROFILE_LEN];
    esp_err_t err = bno_read_profile(profile);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "failed to read BNO055 profile");
        return err;
    }
    err = nvs_save_profile(profile);
    if (err == ESP_OK) {
        imu_calibration_t cal = {0};
        bno_read_calib_stat(&cal);
        s_last_saved_cal = calib_stat_score(&cal);
        ESP_LOGI(TAG, "saved BNO055 profile to NVS (cal score %u)", s_last_saved_cal);
    }
    return err;
}

static void imu_handler_load_nvs(void)
{
    uint8_t profile[BNO055_PROFILE_LEN];
    bool found = false;
    if (nvs_load_profile(profile, &found) == ESP_OK && found) {
        if (bno_write_profile(profile) == ESP_OK) {
            ESP_LOGI(TAG, "restored BNO055 profile from NVS");
        } else {
            ESP_LOGW(TAG, "failed to write BNO055 profile from NVS");
        }
    }

    esp_err_t upr = nvs_load_upright_ref();
    if (upr == ESP_OK) {
        xSemaphoreTake(s_imu_mutex, portMAX_DELAY);
        s_calibration.upright_ref_set = true;
        xSemaphoreGive(s_imu_mutex);
    } else {
        s_upright_ref_set = false;
        s_ref_w = 1.0f;
        s_ref_x = s_ref_y = s_ref_z = 0.0f;
        if (upr == ESP_ERR_NOT_FOUND) {
            ESP_LOGI(TAG, "no upright reference in NVS yet — set once with pole vertical");
        } else {
            ESP_LOGW(TAG, "upright reference not loaded (%s)", esp_err_to_name(upr));
        }
    }
}

static void imu_handler_run_startup_mag_cal(void)
{
    imu_calibration_t cal = {0};
    bno_read_calib_stat(&cal);
    s_calibration = cal;
    s_last_saved_cal = calib_stat_score(&cal);

    if (cal.mag >= IMU_MAG_CAL_MIN_STATUS) {
        ESP_LOGI(TAG, "magnetometer already calibrated (%u/3)", cal.mag);
        s_calibration.mag_cal_ok = true;
        return;
    }

    ESP_LOGI(TAG, "Move pole in figure-8 pattern for magnetometer calibration (%d s max)", IMU_MAG_CAL_TIMEOUT_MS / 1000);

    int64_t start_us = esp_timer_get_time();
    int64_t last_log_us = start_us;
    while ((esp_timer_get_time() - start_us) < (int64_t)IMU_MAG_CAL_TIMEOUT_MS * 1000LL) {
        bno_read_calib_stat(&cal);
        s_calibration = cal;

        int64_t now_us = esp_timer_get_time();
        if ((now_us - last_log_us) >= 5000000LL) {
            ESP_LOGI(TAG, "Mag cal: %u/3 (accel %u/3 gyro %u/3 sys %u/3)", cal.mag, cal.accel, cal.gyro, cal.sys);
            last_log_us = now_us;
        }

        if (cal.mag >= IMU_MAG_CAL_MIN_STATUS) {
            ESP_LOGI(TAG, "magnetometer calibration complete (%u/3)", cal.mag);
            s_calibration.mag_cal_ok = true;
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    bno_read_calib_stat(&cal);
    s_calibration = cal;
    s_calibration.mag_cal_ok = cal.mag >= IMU_MAG_CAL_MIN_STATUS;
    ESP_LOGW(TAG, "Mag calibration incomplete (%u/3) — continuing; avoid metal and re-cal on next boot", cal.mag);
}

static void llh_to_ecef(double lat_deg, double lon_deg, double h_m, double *x, double *y, double *z)
{
    const double a = 6378137.0;
    const double f = 1.0 / 298.257223563;
    const double e2 = f * (2.0 - f);
    double lat = lat_deg * M_PI / 180.0;
    double lon = lon_deg * M_PI / 180.0;
    double sin_lat = sin(lat);
    double cos_lat = cos(lat);
    double sin_lon = sin(lon);
    double cos_lon = cos(lon);
    double N = a / sqrt(1.0 - e2 * sin_lat * sin_lat);
    *x = (N + h_m) * cos_lat * cos_lon;
    *y = (N + h_m) * cos_lat * sin_lon;
    *z = (N * (1.0 - e2) + h_m) * sin_lat;
}

static void ecef_to_llh(double x, double y, double z, double *lat_deg, double *lon_deg, double *h_m)
{
    const double a = 6378137.0;
    const double f = 1.0 / 298.257223563;
    const double b = a * (1.0 - f);
    const double e2 = f * (2.0 - f);
    const double ep2 = (a * a - b * b) / (b * b);

    double p = sqrt(x * x + y * y);
    double th = atan2(a * z, b * p);
    double sin_th = sin(th);
    double cos_th = cos(th);
    double lat = atan2(z + ep2 * b * sin_th * sin_th * sin_th, p - e2 * a * cos_th * cos_th * cos_th);
    double lon = atan2(y, x);
    double sin_lat = sin(lat);
    double N = a / sqrt(1.0 - e2 * sin_lat * sin_lat);
    double h = p / cos(lat) - N;

    *lat_deg = lat * 180.0 / M_PI;
    *lon_deg = lon * 180.0 / M_PI;
    *h_m = h;
}

static void rotate_body_to_ned(float qw, float qx, float qy, float qz, float bx, float by, float bz, float *nx,
                               float *ny, float *nz)
{
    float r00 = 1 - 2 * (qy * qy + qz * qz);
    float r01 = 2 * (qx * qy - qz * qw);
    float r02 = 2 * (qx * qz + qy * qw);
    float r10 = 2 * (qx * qy + qz * qw);
    float r11 = 1 - 2 * (qx * qx + qz * qz);
    float r12 = 2 * (qy * qz - qx * qw);
    float r20 = 2 * (qx * qz - qy * qw);
    float r21 = 2 * (qy * qz + qx * qw);
    float r22 = 1 - 2 * (qx * qx + qy * qy);

    *nx = r00 * bx + r01 * by + r02 * bz;
    *ny = r10 * bx + r11 * by + r12 * bz;
    *nz = r20 * bx + r21 * by + r22 * bz;
}

static void imu_task(void *arg)
{
    (void)arg;
    while (true) {
        if (!s_available) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        float qw, qx, qy, qz;
        if (read_raw_quaternion(&qw, &qx, &qy, &qz) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(IMU_READ_ERROR_RETRY_MS));
            continue;
        }

        float rw = qw;
        float rx = qx;
        float ry = qy;
        float rz = qz;
        apply_upright_ref(rw, rx, ry, rz, &qw, &qx, &qy, &qz);

        imu_attitude_t att = attitude_from_quaternion(qw, qx, qy, qz);

        imu_calibration_t cal = {0};
        if (bno_read_calib_stat(&cal) == ESP_OK) {
            xSemaphoreTake(s_imu_mutex, portMAX_DELAY);
            s_calibration = cal;
            xSemaphoreGive(s_imu_mutex);

            int64_t now_us = esp_timer_get_time();
            uint8_t score = calib_stat_score(&cal);
            if (score > s_last_saved_cal && (now_us - s_last_cal_save_us) >= (int64_t)IMU_CAL_SAVE_INTERVAL_MS * 1000LL) {
                if (imu_handler_save_bno_profile() == ESP_OK) {
                    s_last_cal_save_us = now_us;
                }
            }
        }

        xSemaphoreTake(s_imu_mutex, portMAX_DELAY);
        s_attitude = att;
        xSemaphoreGive(s_imu_mutex);
        vTaskDelay(pdMS_TO_TICKS(IMU_UPDATE_PERIOD_MS));
    }
}

esp_err_t imu_handler_init(void)
{
    s_imu_mutex = xSemaphoreCreateMutex();
    s_available = false;
    s_upright_ref_set = false;
    s_ref_w = 1.0f;
    s_last_saved_cal = 0;
    s_last_cal_save_us = esp_timer_get_time();
    memset(&s_calibration, 0, sizeof(s_calibration));

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = IMU_I2C_PORT,
        .sda_io_num = IMU_I2C_SDA_PIN,
        .scl_io_num = IMU_I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = IMU_BNO055_ADDR,
        .scl_speed_hz = IMU_I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev));

    uint8_t chip = 0;
    esp_err_t err = bno_read(BNO055_REG_CHIP_ID, &chip, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BNO055 I2C read failed on SDA=%d SCL=%d", IMU_I2C_SDA_PIN, IMU_I2C_SCL_PIN);
        return ESP_ERR_NOT_FOUND;
    }
    if (chip != BNO055_CHIP_ID) {
        ESP_LOGE(TAG, "BNO055 not detected (chip=0x%02X, expected 0x%02X)", chip, BNO055_CHIP_ID);
        return ESP_ERR_NOT_FOUND;
    }

    bno_write(BNO055_REG_UNIT_SEL, 0x00);
    bno_set_mode(BNO055_MODE_CONFIG);
    imu_handler_load_nvs();
    bno_set_mode(BNO055_MODE_NDOF);
    imu_handler_run_startup_mag_cal();

    imu_calibration_t cal = {0};
    bno_read_calib_stat(&cal);
    if (calib_stat_score(&cal) > s_last_saved_cal) {
        imu_handler_save_bno_profile();
    }

    s_available = true;
    ESP_LOGI(TAG, "BNO055 initialized (upright ref %s)", s_upright_ref_set ? "loaded" : "not set");
    return ESP_OK;
}

void imu_handler_start_task(void)
{
    xTaskCreatePinnedToCore(imu_task, "imu", 4096, NULL, 7, NULL, 1);
}

imu_attitude_t imu_handler_get_attitude(void)
{
    imu_attitude_t att;
    xSemaphoreTake(s_imu_mutex, portMAX_DELAY);
    att = s_attitude;
    xSemaphoreGive(s_imu_mutex);
    return att;
}

imu_calibration_t imu_handler_get_calibration(void)
{
    imu_calibration_t cal;
    xSemaphoreTake(s_imu_mutex, portMAX_DELAY);
    cal = s_calibration;
    cal.upright_ref_set = s_upright_ref_set;
    xSemaphoreGive(s_imu_mutex);
    return cal;
}

static esp_err_t imu_handler_set_upright_reference(void)
{
    if (!s_available) {
        ws_server_send_event("imu_upright_set", "{\"ok\":false,\"reason\":\"IMU not ready\"}");
        return ESP_ERR_INVALID_STATE;
    }

    float sw = 0, sx = 0, sy = 0, sz = 0;
    float first_w = 0, first_x = 0, first_y = 0, first_z = 0;
    int count = 0;
    for (int i = 0; i < IMU_UPRIGHT_SAMPLE_COUNT; i++) {
        float qw, qx, qy, qz;
        if (read_raw_quaternion(&qw, &qx, &qy, &qz) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(IMU_UPDATE_PERIOD_MS));
            continue;
        }
        /* Keep quaternion double-cover consistent so averaging is stable. */
        if (count == 0) {
            first_w = qw;
            first_x = qx;
            first_y = qy;
            first_z = qz;
        } else if ((qw * first_w + qx * first_x + qy * first_y + qz * first_z) < 0.0f) {
            qw = -qw;
            qx = -qx;
            qy = -qy;
            qz = -qz;
        }
        sw += qw;
        sx += qx;
        sy += qy;
        sz += qz;
        count++;
        vTaskDelay(pdMS_TO_TICKS(IMU_UPDATE_PERIOD_MS));
    }

    if (count < 3) {
        ws_server_send_event("imu_upright_set", "{\"ok\":false,\"reason\":\"too few IMU samples\"}");
        return ESP_ERR_INVALID_STATE;
    }

    s_ref_w = sw / (float)count;
    s_ref_x = sx / (float)count;
    s_ref_y = sy / (float)count;
    s_ref_z = sz / (float)count;
    quat_normalize(&s_ref_w, &s_ref_x, &s_ref_y, &s_ref_z);

    esp_err_t err = nvs_save_upright_ref();
    if (err != ESP_OK) {
        s_upright_ref_set = false;
        ESP_LOGW(TAG, "failed to persist upright reference — not applying");
        ws_server_send_event("imu_upright_set", "{\"ok\":false,\"reason\":\"NVS save failed\"}");
        return err;
    }

    s_upright_ref_set = true;
    xSemaphoreTake(s_imu_mutex, portMAX_DELAY);
    s_calibration.upright_ref_set = true;
    xSemaphoreGive(s_imu_mutex);

    ESP_LOGI(TAG, "upright reference set and persisted (w=%.3f x=%.3f y=%.3f z=%.3f)", s_ref_w, s_ref_x, s_ref_y,
             s_ref_z);
    ws_server_send_event("imu_upright_set", "{\"ok\":true,\"persisted\":true}");
    return ESP_OK;
}

void imu_handler_handle_command(const char *json)
{
    if (!json) {
        return;
    }

    cJSON *root = cJSON_Parse(json);
    if (!root) {
        return;
    }

    cJSON *cmd = cJSON_GetObjectItem(root, "cmd");
    if (cJSON_IsString(cmd) && strcmp(cmd->valuestring, "set_imu_upright_ref") == 0) {
        imu_handler_set_upright_reference();
    } else if (cJSON_IsString(cmd) && strcmp(cmd->valuestring, "save_imu_cal") == 0) {
        if (imu_handler_save_bno_profile() != ESP_OK) {
            ws_server_send_event("imu_cal_saved", "{\"ok\":false}");
        } else {
            ws_server_send_event("imu_cal_saved", "{\"ok\":true}");
        }
    }

    cJSON_Delete(root);
}

gnss_position_t imu_handler_compensate_with_attitude(const gnss_position_t *antenna, float hi_m,
                                                     const imu_attitude_t *att)
{
    gnss_position_t out = {0};
    if (!antenna || !antenna->valid) {
        return out;
    }

    if (!att || !att->valid || !s_available) {
        out = *antenna;
        out.h_msl_m -= hi_m;
        out.h_ell_m -= hi_m;
        out.valid = true;
        return out;
    }

    /* HI is the full ARP -> pole tip distance measured by the operator.
     * Do NOT add the fixed lever-arm Z segments here — that double-counts. */
    float bx = LEVER_ARM_ANT_TO_IMU_X + LEVER_ARM_IMU_TO_TIP_X;
    float by = LEVER_ARM_ANT_TO_IMU_Y + LEVER_ARM_IMU_TO_TIP_Y;
    float bz = hi_m;

    float qw = att->quat_w;
    float qx = att->quat_x;
    float qy = att->quat_y;
    float qz = att->quat_z;
    quat_normalize(&qw, &qx, &qy, &qz);

    float enu_e = 0;
    float enu_n = 0;
    float enu_u = 0;
    rotate_body_to_ned(qw, qx, qy, qz, bx, by, bz, &enu_e, &enu_n, &enu_u);

    /* ECEF requires ellipsoidal (WGS84) height; MSL is derived after. */
    double geoid_sep_m = antenna->h_ell_m - antenna->h_msl_m;
    double ax, ay, az;
    llh_to_ecef(antenna->lat_deg, antenna->lon_deg, antenna->h_ell_m, &ax, &ay, &az);

    double lat_r = antenna->lat_deg * M_PI / 180.0;
    double lon_r = antenna->lon_deg * M_PI / 180.0;
    double sin_lat = sin(lat_r);
    double cos_lat = cos(lat_r);
    double sin_lon = sin(lon_r);
    double cos_lon = cos(lon_r);

    double dx = -sin_lon * enu_e - sin_lat * cos_lon * enu_n + cos_lat * cos_lon * enu_u;
    double dy = cos_lon * enu_e - sin_lat * sin_lon * enu_n + cos_lat * sin_lon * enu_u;
    double dz = cos_lat * enu_n + sin_lat * enu_u;

    double tx = ax - dx;
    double ty = ay - dy;
    double tz = az - dz;

    ecef_to_llh(tx, ty, tz, &out.lat_deg, &out.lon_deg, &out.h_ell_m);
    out.h_msl_m = out.h_ell_m - geoid_sep_m;
    out.valid = true;
    return out;
}

gnss_position_t imu_handler_compensate(const gnss_position_t *antenna, float hi_m)
{
    imu_attitude_t att = imu_handler_get_attitude();
    return imu_handler_compensate_with_attitude(antenna, hi_m, &att);
}
