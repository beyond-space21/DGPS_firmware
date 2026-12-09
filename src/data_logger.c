#include "data_logger.h"

#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "cJSON.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hardware_config.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"

static const char *TAG = "logger";

typedef struct {
    uint8_t data[512];
    uint16_t len;
} raw_msg_t;

static bool s_ready;
static char s_session_path[96];
static FILE *s_csv;
static FILE *s_geojson;
static FILE *s_raw;
static bool s_geojson_first;
static QueueHandle_t s_raw_queue;
static SemaphoreHandle_t s_log_mutex;

static esp_err_t mount_sd(void)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_1BIT;
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.clk = SDMMC_CLK_PIN;
    slot.cmd = SDMMC_CMD_PIN;
    slot.d0 = SDMMC_D0_PIN;
    slot.width = 1;

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };

    sdmmc_card_t *card = NULL;
    esp_err_t ret = esp_vfs_fat_sdmmc_mount(SDMMC_MOUNT_POINT, &host, &slot, &mount_cfg, &card);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed: %s", esp_err_to_name(ret));
        return ret;
    }
    sdmmc_card_print_info(stdout, card);
    return ESP_OK;
}

static void create_session_dir(void)
{
    time_t now = time(NULL);
    struct tm t;
    localtime_r(&now, &t);
    snprintf(s_session_path, sizeof(s_session_path), SDMMC_MOUNT_POINT "/%04d%02d%02d_%02d%02d%02d", t.tm_year + 1900,
             t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec);
    mkdir(s_session_path, 0755);

    char path[128];
    snprintf(path, sizeof(path), "%s/points.csv", s_session_path);
    s_csv = fopen(path, "w");
    if (s_csv) {
        fprintf(s_csv, "point_id,timestamp_ms,lat,lon,h_msl,h_ell,comp_lat,comp_lon,comp_h,comp_h_ell,hi_m,numSV,pDOP,carrSoln,"
                     "hAcc_m,vAcc_m,tilt_deg,horiz_std_m,vert_std_m,mode,occ,pair_delta_m,accepted,qc\n");
    }

    snprintf(path, sizeof(path), "%s/points.geojson", s_session_path);
    s_geojson = fopen(path, "w");
    if (s_geojson) {
        fprintf(s_geojson, "{\"type\":\"FeatureCollection\",\"features\":[\n");
        s_geojson_first = true;
    }

    snprintf(path, sizeof(path), "%s/raw.ubx", s_session_path);
    s_raw = fopen(path, "ab");
}

static void raw_writer_task(void *arg)
{
    (void)arg;
    raw_msg_t msg;
    while (true) {
        if (xQueueReceive(s_raw_queue, &msg, portMAX_DELAY) == pdTRUE) {
            xSemaphoreTake(s_log_mutex, portMAX_DELAY);
            if (s_raw) {
                fwrite(msg.data, 1, msg.len, s_raw);
                fflush(s_raw);
            }
            xSemaphoreGive(s_log_mutex);
        }
    }
}

esp_err_t data_logger_init(void)
{
    s_log_mutex = xSemaphoreCreateMutex();
    s_raw_queue = xQueueCreate(16, sizeof(raw_msg_t));
    if (mount_sd() == ESP_OK) {
        create_session_dir();
        s_ready = true;
        xTaskCreate(raw_writer_task, "raw_log", 4096, NULL, 4, NULL);
        ESP_LOGI(TAG, "session: %s", s_session_path);
    } else {
        ESP_LOGW(TAG, "continuing without SD card");
        s_ready = false;
    }
    return ESP_OK;
}

bool data_logger_is_ready(void)
{
    return s_ready;
}

esp_err_t data_logger_record_point(const survey_point_t *point)
{
    if (!point) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_log_mutex, portMAX_DELAY);
    if (s_csv) {
        fprintf(s_csv, "%s,%llu,%.9f,%.9f,%.4f,%.4f,%.9f,%.9f,%.4f,%.4f,%.2f,%u,%.2f,%u,%.4f,%.4f,%.2f,%.4f,%.4f,%s,%u,%.4f,%d,%s\n",
                point->point_id, (unsigned long long)point->gps_timestamp_ms, point->antenna.lat_deg,
                point->antenna.lon_deg, point->antenna.h_msl_m, point->antenna.h_ell_m, point->compensated.lat_deg,
                point->compensated.lon_deg, point->compensated.h_msl_m, point->compensated.h_ell_m, point->hi_m,
                point->quality.num_sv, point->quality.p_dop, point->quality.carr_soln, point->quality.h_acc_m,
                point->quality.v_acc_m, point->imu.tilt_deg, point->horiz_std_m, point->vert_std_m,
                point->mode == SURVEY_MODE_CONTROL ? "control" : "topo", (unsigned)point->occupation_index,
                point->pair_delta_m, point->accepted ? 1 : 0, point->qc_message);
        fflush(s_csv);
    }
    if (s_geojson) {
        if (!s_geojson_first) {
            fprintf(s_geojson, ",\n");
        }
        fprintf(s_geojson,
                "{\"type\":\"Feature\",\"geometry\":{\"type\":\"Point\",\"coordinates\":[%.8f,%.8f,%.3f]},"
                "\"properties\":{\"point_id\":\"%s\",\"comp_lat\":%.8f,\"comp_lon\":%.8f,\"comp_h\":%.3f,\"hi_m\":%.2f,"
                "\"horiz_std_m\":%.4f,\"vert_std_m\":%.4f}}",
                point->compensated.lon_deg, point->compensated.lat_deg, point->compensated.h_msl_m, point->point_id,
                point->compensated.lat_deg, point->compensated.lon_deg, point->compensated.h_msl_m, point->hi_m,
                point->horiz_std_m, point->vert_std_m);
        s_geojson_first = false;
        fflush(s_geojson);
    }
    xSemaphoreGive(s_log_mutex);
    return ESP_OK;
}

esp_err_t data_logger_write_raw(const uint8_t *data, size_t len)
{
    if (!data || len == 0 || len > sizeof(((raw_msg_t *)0)->data)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_ready || !s_raw_queue) {
        return ESP_ERR_INVALID_STATE;
    }
    raw_msg_t msg = {0};
    msg.len = (uint16_t)len;
    memcpy(msg.data, data, len);
    if (xQueueSend(s_raw_queue, &msg, 0) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t data_logger_export_session(void)
{
    xSemaphoreTake(s_log_mutex, portMAX_DELAY);
    if (s_geojson) {
        fprintf(s_geojson, "\n]}\n");
        fclose(s_geojson);
        s_geojson = NULL;
    }
    if (s_csv) {
        fflush(s_csv);
    }
    char path[128];
    snprintf(path, sizeof(path), "%s/session.json", s_session_path);
    FILE *f = fopen(path, "w");
    if (f) {
        fprintf(f, "{\"session_path\":\"%s\",\"exported\":true}\n", s_session_path);
        fclose(f);
    }
    xSemaphoreGive(s_log_mutex);
    ESP_LOGI(TAG, "session exported");
    return ESP_OK;
}

const char *data_logger_session_path(void)
{
    return s_session_path;
}

esp_err_t data_logger_save_session_points(const survey_point_t *points, uint32_t count)
{
    if (!s_ready || !points) {
        return ESP_ERR_INVALID_STATE;
    }

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "points");
    for (uint32_t i = 0; i < count; i++) {
        const survey_point_t *p = &points[i];
        cJSON *o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "point_id", p->point_id);
        cJSON_AddNumberToObject(o, "timestamp_ms", (double)p->gps_timestamp_ms);
        cJSON_AddNumberToObject(o, "lat", p->antenna.lat_deg);
        cJSON_AddNumberToObject(o, "lon", p->antenna.lon_deg);
        cJSON_AddNumberToObject(o, "h_msl", p->antenna.h_msl_m);
        cJSON_AddNumberToObject(o, "h_ell", p->antenna.h_ell_m);
        cJSON_AddNumberToObject(o, "comp_lat", p->compensated.lat_deg);
        cJSON_AddNumberToObject(o, "comp_lon", p->compensated.lon_deg);
        cJSON_AddNumberToObject(o, "comp_h", p->compensated.h_msl_m);
        cJSON_AddNumberToObject(o, "comp_h_ell", p->compensated.h_ell_m);
        cJSON_AddNumberToObject(o, "hi_m", p->hi_m);
        cJSON_AddNumberToObject(o, "horiz_std_m", p->horiz_std_m);
        cJSON_AddNumberToObject(o, "vert_std_m", p->vert_std_m);
        cJSON_AddStringToObject(o, "mode", p->mode == SURVEY_MODE_CONTROL ? "control" : "topo");
        cJSON_AddNumberToObject(o, "occupation_index", p->occupation_index);
        cJSON_AddNumberToObject(o, "pair_delta_m", p->pair_delta_m);
        cJSON_AddNumberToObject(o, "pair_delta_v_m", p->pair_delta_v_m);
        cJSON_AddBoolToObject(o, "accepted", p->accepted);
        cJSON_AddStringToObject(o, "qc", p->qc_message);
        cJSON_AddItemToArray(arr, o);
    }

    char *text = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!text) {
        return ESP_ERR_NO_MEM;
    }

    char path[128];
    snprintf(path, sizeof(path), "%s/session_points.json", s_session_path);
    xSemaphoreTake(s_log_mutex, portMAX_DELAY);
    FILE *f = fopen(path, "w");
    if (f) {
        fputs(text, f);
        fclose(f);
    }
    /* Also keep a well-known latest pointer for boot reload. */
    FILE *latest = fopen(SDMMC_MOUNT_POINT "/latest_session.txt", "w");
    if (latest) {
        fprintf(latest, "%s\n", s_session_path);
        fclose(latest);
    }
    xSemaphoreGive(s_log_mutex);
    free(text);
    return ESP_OK;
}

static void parse_point_json(cJSON *o, survey_point_t *p)
{
    memset(p, 0, sizeof(*p));
    cJSON *v;
    if ((v = cJSON_GetObjectItem(o, "point_id")) && cJSON_IsString(v)) {
        strncpy(p->point_id, v->valuestring, sizeof(p->point_id) - 1);
    }
    if ((v = cJSON_GetObjectItem(o, "timestamp_ms")) && cJSON_IsNumber(v)) {
        p->gps_timestamp_ms = (uint64_t)v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "lat")) && cJSON_IsNumber(v)) {
        p->antenna.lat_deg = v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "lon")) && cJSON_IsNumber(v)) {
        p->antenna.lon_deg = v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "h_msl")) && cJSON_IsNumber(v)) {
        p->antenna.h_msl_m = v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "h_ell")) && cJSON_IsNumber(v)) {
        p->antenna.h_ell_m = v->valuedouble;
    }
    p->antenna.valid = true;
    if ((v = cJSON_GetObjectItem(o, "comp_lat")) && cJSON_IsNumber(v)) {
        p->compensated.lat_deg = v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "comp_lon")) && cJSON_IsNumber(v)) {
        p->compensated.lon_deg = v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "comp_h")) && cJSON_IsNumber(v)) {
        p->compensated.h_msl_m = v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "comp_h_ell")) && cJSON_IsNumber(v)) {
        p->compensated.h_ell_m = v->valuedouble;
    }
    p->compensated.valid = true;
    if ((v = cJSON_GetObjectItem(o, "hi_m")) && cJSON_IsNumber(v)) {
        p->hi_m = (float)v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "horiz_std_m")) && cJSON_IsNumber(v)) {
        p->horiz_std_m = (float)v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "vert_std_m")) && cJSON_IsNumber(v)) {
        p->vert_std_m = (float)v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "mode")) && cJSON_IsString(v)) {
        p->mode = (strcmp(v->valuestring, "control") == 0) ? SURVEY_MODE_CONTROL : SURVEY_MODE_TOPO;
    }
    if ((v = cJSON_GetObjectItem(o, "occupation_index")) && cJSON_IsNumber(v)) {
        p->occupation_index = (uint8_t)v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "pair_delta_m")) && cJSON_IsNumber(v)) {
        p->pair_delta_m = (float)v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "pair_delta_v_m")) && cJSON_IsNumber(v)) {
        p->pair_delta_v_m = (float)v->valuedouble;
    }
    if ((v = cJSON_GetObjectItem(o, "accepted"))) {
        p->accepted = cJSON_IsTrue(v);
    }
    if ((v = cJSON_GetObjectItem(o, "qc")) && cJSON_IsString(v)) {
        strncpy(p->qc_message, v->valuestring, sizeof(p->qc_message) - 1);
    }
    p->passed_qc = p->accepted;
}

uint32_t data_logger_load_session_points(survey_point_t *out, uint32_t max_out)
{
    if (!s_ready || !out || max_out == 0) {
        return 0;
    }

    char session[96] = {0};
    FILE *latest = fopen(SDMMC_MOUNT_POINT "/latest_session.txt", "r");
    if (!latest) {
        return 0;
    }
    if (!fgets(session, sizeof(session), latest)) {
        fclose(latest);
        return 0;
    }
    fclose(latest);
    size_t n = strlen(session);
    while (n > 0 && (session[n - 1] == '\n' || session[n - 1] == '\r')) {
        session[--n] = '\0';
    }

    char path[128];
    snprintf(path, sizeof(path), "%s/session_points.json", session);
    FILE *f = fopen(path, "r");
    if (!f) {
        return 0;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || sz > 256 * 1024) {
        fclose(f);
        return 0;
    }
    char *buf = malloc((size_t)sz + 1);
    if (!buf) {
        fclose(f);
        return 0;
    }
    size_t rd = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    buf[rd] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) {
        return 0;
    }
    cJSON *arr = cJSON_GetObjectItem(root, "points");
    uint32_t count = 0;
    if (cJSON_IsArray(arr)) {
        cJSON *item;
        cJSON_ArrayForEach(item, arr) {
            if (count >= max_out) {
                break;
            }
            parse_point_json(item, &out[count]);
            count++;
        }
    }
    cJSON_Delete(root);
    ESP_LOGI(TAG, "reloaded %lu points from %s", (unsigned long)count, path);
    return count;
}
