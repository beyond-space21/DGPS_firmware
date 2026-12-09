#include "ubx_comm.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hardware_config.h"

static const char *TAG = "ubx";

#define UBX_SYNC1 0xB5
#define UBX_SYNC2 0x62
#define UBX_CLASS_NAV 0x01
#define UBX_CLASS_CFG 0x06
#define UBX_ID_NAV_PVT 0x07
#define UBX_ID_NAV_HPPOSLLH 0x14
#define UBX_ID_CFG_MSG 0x01
#define GNSS_HP_STALE_MS 2000
#define UBX_ID_CFG_RATE 0x08
#define UBX_ID_CFG_PRT 0x00

#define UBX_PROBE_TIMEOUT_MS 10000
#define UBX_PROBE_LOG_INTERVAL_MS 1000
#define UBX_PROBE_OTHER_SAMPLE_MAX 24
#define UART_READ_CHUNK_MS 100

/* Vendor protocol (0x42 0x4B): enable PVT + SAT + HPPOLLH output */
static const uint8_t VENDOR_CMD_ENABLE_PVT_SAT_HPPOLLH[] = {
    0x42, 0x4B, 0x9D, 0xB5, 0x26, 0x02, 0x00, 0x0C, 0x55, 0x55, 0x00, 0x01,
    0x00, 0x00, 0x00, 0x0F, 0x00, 0x00, 0x09, 0x01,
};

static SemaphoreHandle_t s_gnss_mutex;
static gnss_quality_t s_quality;
static char s_gga_line[128];
static char s_nmea_gga_line[128];
static uint8_t s_nmea_gga_quality;
static uint8_t s_nmea_gga_num_sv;
static float s_nmea_gga_hdop;
static uint32_t s_nmea_gga_timestamp_ms;
static ubx_msg_stat_t s_msg_stats[DGPS_MAX_UBX_MSG_STATS];
static int64_t s_msg_last_seen_us[DGPS_MAX_UBX_MSG_STATS];
static ubx_raw_cb_t s_raw_cb;
static void *s_raw_user;
static uint32_t s_hp_timestamp_ms;
static bool s_hp_valid;
static uint8_t s_gga_hour;
static uint8_t s_gga_min;
static uint8_t s_gga_sec;

static const char *ubx_msg_name(uint8_t cls, uint8_t id)
{
    if (cls == 0x01 && id == 0x07) return "NAV-PVT";
    if (cls == 0x01 && id == 0x35) return "NAV-SAT";
    if (cls == 0x01 && id == 0x14) return "NAV-HPPOSLLH";
    if (cls == 0x02 && id == 0x15) return "RXM-RAWX";
    if (cls == 0x02 && id == 0x13) return "RXM-SFRBX";
    if (cls == 0x05 && id == 0x01) return "ACK-ACK";
    if (cls == 0x05 && id == 0x00) return "ACK-NAK";
    if (cls == 0x06 && id == 0x01) return "CFG-MSG";
    if (cls == 0x06 && id == 0x08) return "CFG-RATE";
    if (cls == 0x06 && id == 0x00) return "CFG-PRT";
    return NULL;
}

static void update_msg_stat(uint8_t cls, uint8_t id)
{
    int slot = -1;
    int free_slot = -1;
    int least_slot = 0;
    uint32_t least_count = UINT32_MAX;
    int64_t now_us = esp_timer_get_time();

    xSemaphoreTake(s_gnss_mutex, portMAX_DELAY);
    for (int i = 0; i < DGPS_MAX_UBX_MSG_STATS; i++) {
        if (s_msg_stats[i].active && s_msg_stats[i].cls == cls && s_msg_stats[i].id == id) {
            slot = i;
            break;
        }
        if (!s_msg_stats[i].active && free_slot < 0) {
            free_slot = i;
        }
        if (s_msg_stats[i].count < least_count) {
            least_count = s_msg_stats[i].count;
            least_slot = i;
        }
    }

    if (slot < 0) {
        slot = free_slot >= 0 ? free_slot : least_slot;
        memset(&s_msg_stats[slot], 0, sizeof(s_msg_stats[slot]));
        s_msg_stats[slot].cls = cls;
        s_msg_stats[slot].id = id;
        s_msg_stats[slot].active = true;
        const char *name = ubx_msg_name(cls, id);
        if (name) {
            strncpy(s_msg_stats[slot].name, name, sizeof(s_msg_stats[slot].name) - 1);
        } else {
            snprintf(s_msg_stats[slot].name, sizeof(s_msg_stats[slot].name), "0x%02X-0x%02X", cls, id);
        }
    }

    ubx_msg_stat_t *st = &s_msg_stats[slot];
    if (st->count > 0) {
        float dt_s = 0.0f;
        if (s_msg_last_seen_us[slot] > 0) {
            dt_s = (float)(now_us - s_msg_last_seen_us[slot]) / 1000000.0f;
        }
        if (dt_s > 0.0f) {
            float inst = 1.0f / dt_s;
            st->freq_hz = st->freq_hz <= 0.0f ? inst : (st->freq_hz * 0.7f) + (inst * 0.3f);
        }
    }
    s_msg_last_seen_us[slot] = now_us;
    st->count++;
    xSemaphoreGive(s_gnss_mutex);
}

static void ubx_checksum(const uint8_t *data, uint16_t len, uint8_t *ck_a, uint8_t *ck_b)
{
    uint8_t a = 0;
    uint8_t b = 0;
    for (uint16_t i = 0; i < len; i++) {
        a = (uint8_t)(a + data[i]);
        b = (uint8_t)(b + a);
    }
    *ck_a = a;
    *ck_b = b;
}

static esp_err_t ubx_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
    uint8_t hdr[6];
    hdr[0] = UBX_SYNC1;
    hdr[1] = UBX_SYNC2;
    hdr[2] = cls;
    hdr[3] = id;
    hdr[4] = (uint8_t)(len & 0xFF);
    hdr[5] = (uint8_t)(len >> 8);

    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    ubx_checksum(&hdr[2], 4, &ck_a, &ck_b);
    if (len > 0 && payload) {
        for (uint16_t i = 0; i < len; i++) {
            ck_a = (uint8_t)(ck_a + payload[i]);
            ck_b = (uint8_t)(ck_b + ck_a);
        }
    }

    uart_write_bytes(GNSS_UART_NUM, (const char *)hdr, sizeof(hdr));
    if (len > 0 && payload) {
        uart_write_bytes(GNSS_UART_NUM, (const char *)payload, len);
    }
    uint8_t ck[2] = {ck_a, ck_b};
    uart_write_bytes(GNSS_UART_NUM, (const char *)ck, sizeof(ck));
    return ESP_OK;
}

static int gga_quality_from_quality(const gnss_quality_t *q)
{
    if (q->carr_soln == 2) {
        return 4;
    }
    if (q->carr_soln == 1) {
        return 5;
    }
    if (q->fix_type >= 2) {
        return 1;
    }
    return 0;
}

static void build_gga_from_quality(const gnss_quality_t *q, uint8_t hour, uint8_t min, uint8_t sec)
{
    int gga_q = gga_quality_from_quality(q);
    double alat = fabs(q->pos.lat_deg);
    double alon = fabs(q->pos.lon_deg);
    int lat_deg = (int)alat;
    int lon_deg = (int)alon;
    double lat_mm = (alat - lat_deg) * 60.0;
    double lon_mm = (alon - lon_deg) * 60.0;

    double geoid_sep_m = q->pos.h_ell_m - q->pos.h_msl_m;
    char body[160];
    snprintf(body, sizeof(body),
             "GPGGA,%02u%02u%02u.00,%02d%07.4f,%c,%03d%07.4f,%c,%d,%u,%.1f,%.3f,M,%.3f,M,,",
             (unsigned)hour, (unsigned)min, (unsigned)sec, lat_deg, lat_mm,
             q->pos.lat_deg >= 0 ? 'N' : 'S', lon_deg, lon_mm, q->pos.lon_deg >= 0 ? 'E' : 'W', gga_q,
             (unsigned)q->num_sv, (double)q->p_dop, q->pos.h_msl_m, geoid_sep_m);

    uint8_t cs = 0;
    for (const char *c = body; *c; c++) {
        cs ^= (uint8_t)(*c);
    }
    snprintf(s_gga_line, sizeof(s_gga_line), "$%s*%02X", body, cs);
}

static bool hp_data_fresh(uint32_t now_ms)
{
    return s_hp_valid && s_hp_timestamp_ms > 0 && (now_ms - s_hp_timestamp_ms) < GNSS_HP_STALE_MS;
}

/* UBX-NAV-HPPOSLLH (36 bytes):
 *  0  version U1        3  flags X1 (bit0 invalidLlh)
 *  4  iTOW U4           8  lon I4 (1e-7 deg)      12 lat I4 (1e-7 deg)
 * 16  height I4 (mm, ellipsoid)                   20 hMSL I4 (mm)
 * 24  lonHp I1 (1e-9 deg)  25 latHp I1 (1e-9 deg)
 * 26  heightHp I1 (0.1 mm) 27 hMSLHp I1 (0.1 mm)
 * 28  hAcc U4 (0.1 mm)     32 vAcc U4 (0.1 mm)
 */
static void parse_nav_hpposllh(const uint8_t *p, uint16_t len)
{
    static bool s_dumped_first_frame;
    if (!s_dumped_first_frame) {
        s_dumped_first_frame = true;
        /* One-time dump so the clone chip's layout can be verified against the UBX spec. */
        ESP_LOGI(TAG, "first NAV-HPPOSLLH frame, len=%u (expect 36, version byte=0x%02X)", len, len > 0 ? p[0] : 0);
        ESP_LOG_BUFFER_HEXDUMP(TAG, p, len, ESP_LOG_INFO);
    }

    if (len < 36) {
        return;
    }
    if (p[3] & 0x01) { /* invalidLlh */
        return;
    }

    int32_t lon = (int32_t)(p[8] | (p[9] << 8) | (p[10] << 16) | (p[11] << 24));
    int32_t lat = (int32_t)(p[12] | (p[13] << 8) | (p[14] << 16) | (p[15] << 24));
    int32_t h_ell = (int32_t)(p[16] | (p[17] << 8) | (p[18] << 16) | (p[19] << 24));
    int32_t h_msl = (int32_t)(p[20] | (p[21] << 8) | (p[22] << 16) | (p[23] << 24));
    int8_t lon_hp = (int8_t)p[24];
    int8_t lat_hp = (int8_t)p[25];
    int8_t h_ell_hp = (int8_t)p[26];
    int8_t h_msl_hp = (int8_t)p[27];
    uint32_t h_acc_01mm = (uint32_t)(p[28] | (p[29] << 8) | (p[30] << 16) | (p[31] << 24));
    uint32_t v_acc_01mm = (uint32_t)(p[32] | (p[33] << 8) | (p[34] << 16) | (p[35] << 24));
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

    xSemaphoreTake(s_gnss_mutex, portMAX_DELAY);
    s_hp_valid = true;
    s_hp_timestamp_ms = now_ms;
    s_quality.pos.lon_deg = lon * 1e-7 + lon_hp * 1e-9;
    s_quality.pos.lat_deg = lat * 1e-7 + lat_hp * 1e-9;
    s_quality.pos.h_ell_m = h_ell * 1e-3 + h_ell_hp * 1e-4;
    s_quality.pos.h_msl_m = h_msl * 1e-3 + h_msl_hp * 1e-4;
    s_quality.pos.valid = true;
    s_quality.h_acc_m = h_acc_01mm * 1e-4f;
    s_quality.v_acc_m = v_acc_01mm * 1e-4f;
    build_gga_from_quality(&s_quality, s_gga_hour, s_gga_min, s_gga_sec);
    xSemaphoreGive(s_gnss_mutex);
}

static void parse_nav_pvt(const uint8_t *p, uint16_t len)
{
    if (len < 92) {
        return;
    }

    gnss_quality_t q = {0};
    q.fix_type = p[20];
    q.num_sv = p[23];
    int32_t lon = (int32_t)(p[24] | (p[25] << 8) | (p[26] << 16) | (p[27] << 24));
    int32_t lat = (int32_t)(p[28] | (p[29] << 8) | (p[30] << 16) | (p[31] << 24));
    int32_t h_ell = (int32_t)(p[32] | (p[33] << 8) | (p[34] << 16) | (p[35] << 24));
    int32_t h_msl = (int32_t)(p[36] | (p[37] << 8) | (p[38] << 16) | (p[39] << 24));
    uint32_t h_acc_mm = (uint32_t)(p[40] | (p[41] << 8) | (p[42] << 16) | (p[43] << 24));
    uint32_t v_acc_mm = (uint32_t)(p[44] | (p[45] << 8) | (p[46] << 16) | (p[47] << 24));
    uint16_t p_dop = (uint16_t)(p[76] | (p[77] << 8));
    /* NAV-PVT flags (offset 21): bit0 gnssFixOK, bit1 diffSoln, bits 7:6 carrSoln. */
    uint8_t flags = p[21];
    q.carr_soln = (flags >> 6) & 0x03;
    q.p_dop = p_dop * 0.01f;
    q.valid = (flags & 0x01) != 0;
    q.timestamp_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

    xSemaphoreTake(s_gnss_mutex, portMAX_DELAY);
    q.pos.lon_deg = lon * 1e-7;
    q.pos.lat_deg = lat * 1e-7;
    q.pos.h_ell_m = h_ell * 1e-3;
    q.pos.h_msl_m = h_msl * 1e-3;
    q.pos.valid = q.valid;
    if (hp_data_fresh(q.timestamp_ms)) {
        q.pos = s_quality.pos;
        q.h_acc_m = s_quality.h_acc_m;
        q.v_acc_m = s_quality.v_acc_m;
    } else {
        q.h_acc_m = h_acc_mm * 1e-3f;
        q.v_acc_m = v_acc_mm * 1e-3f;
    }
    s_quality.fix_type = q.fix_type;
    s_quality.carr_soln = q.carr_soln;
    s_quality.num_sv = q.num_sv;
    s_quality.p_dop = q.p_dop;
    s_quality.valid = q.valid;
    s_quality.timestamp_ms = q.timestamp_ms;
    if (!hp_data_fresh(q.timestamp_ms)) {
        s_quality.pos = q.pos;
        s_quality.h_acc_m = q.h_acc_m;
        s_quality.v_acc_m = q.v_acc_m;
    }
    s_gga_hour = p[8];
    s_gga_min = p[9];
    s_gga_sec = p[10];
    build_gga_from_quality(&s_quality, s_gga_hour, s_gga_min, s_gga_sec);
    xSemaphoreGive(s_gnss_mutex);
}

static void handle_ubx_frame(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
    update_msg_stat(cls, id);
    if (cls == UBX_CLASS_NAV && id == UBX_ID_NAV_PVT) {
        parse_nav_pvt(payload, len);
    } else if (cls == UBX_CLASS_NAV && id == UBX_ID_NAV_HPPOSLLH) {
        parse_nav_hpposllh(payload, len);
    }
    if (s_raw_cb) {
        uint8_t frame[512];
        if (len + 8 <= sizeof(frame)) {
            frame[0] = UBX_SYNC1;
            frame[1] = UBX_SYNC2;
            frame[2] = cls;
            frame[3] = id;
            frame[4] = (uint8_t)(len & 0xFF);
            frame[5] = (uint8_t)(len >> 8);
            memcpy(&frame[6], payload, len);
            uint8_t ck_a = 0;
            uint8_t ck_b = 0;
            ubx_checksum(&frame[2], (uint16_t)(len + 4), &ck_a, &ck_b);
            frame[6 + len] = ck_a;
            frame[7 + len] = ck_b;
            s_raw_cb(frame, len + 8, s_raw_user);
        }
    }
}

static void handle_nmea_line(const char *line)
{
    if (!line || line[0] != '$') {
        return;
    }
    if (strncmp(line, "$GPGGA,", 7) != 0 && strncmp(line, "$GNGGA,", 7) != 0) {
        return;
    }

    char copy[128];
    strncpy(copy, line, sizeof(copy) - 1);
    copy[sizeof(copy) - 1] = '\0';

    uint8_t quality = 0;
    uint8_t num_sv = 0;
    float hdop = 0.0f;
    int field = 0;
    char *saveptr = NULL;
    for (char *tok = strtok_r(copy, ",", &saveptr); tok; tok = strtok_r(NULL, ",", &saveptr)) {
        field++;
        if (field == 7) {
            quality = (uint8_t)atoi(tok);
        } else if (field == 8) {
            num_sv = (uint8_t)atoi(tok);
        } else if (field == 9) {
            hdop = strtof(tok, NULL);
            break;
        }
    }

    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    xSemaphoreTake(s_gnss_mutex, portMAX_DELAY);
    strncpy(s_nmea_gga_line, line, sizeof(s_nmea_gga_line) - 1);
    s_nmea_gga_line[sizeof(s_nmea_gga_line) - 1] = '\0';
    s_nmea_gga_quality = quality;
    s_nmea_gga_num_sv = num_sv;
    s_nmea_gga_hdop = hdop;
    s_nmea_gga_timestamp_ms = now_ms;
    if (quality == 4 || quality == 5) {
        /* Receiver's own GGA is authoritative for RTK float/fixed state on this module. */
        s_quality.valid = true;
        s_quality.fix_type = 3;
        s_quality.carr_soln = (quality == 4) ? 2 : 1;
        if (num_sv > 0) {
            s_quality.num_sv = num_sv;
        }
        if (hdop > 0.0f) {
            s_quality.p_dop = hdop;
        }
        s_quality.timestamp_ms = now_ms;
    } else if (quality == 2 && s_quality.fix_type < 2) {
        s_quality.valid = true;
        s_quality.fix_type = 2;
        s_quality.timestamp_ms = now_ms;
    } else if (quality == 1 && s_quality.fix_type < 2) {
        s_quality.valid = true;
        s_quality.fix_type = 3;
        s_quality.timestamp_ms = now_ms;
    }
    xSemaphoreGive(s_gnss_mutex);

}

static void uart_rx_task(void *arg)
{
    (void)arg;
    uint8_t byte;
    enum { S_SYNC1, S_SYNC2, S_CLASS, S_ID, S_LEN1, S_LEN2, S_PAYLOAD, S_CK_A, S_CK_B } state = S_SYNC1;
    uint8_t cls = 0;
    uint8_t id = 0;
    uint16_t plen = 0;
    uint16_t pi = 0;
    uint8_t payload[256];
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    char nmea[128];
    size_t nmea_len = 0;

    while (true) {
        int n = uart_read_bytes(GNSS_UART_NUM, &byte, 1, pdMS_TO_TICKS(50));
        if (n <= 0) {
            continue;
        }

        if (byte == '$') {
            nmea_len = 0;
        }
        if (nmea_len < sizeof(nmea) - 1) {
            nmea[nmea_len++] = (char)byte;
        }
        if (byte == '\n' && nmea_len > 0) {
            nmea[nmea_len] = '\0';
            handle_nmea_line(nmea);
            nmea_len = 0;
        } else if (byte == '\r' && nmea_len > 0) {
            nmea[nmea_len] = '\0';
            handle_nmea_line(nmea);
        }

        switch (state) {
        case S_SYNC1:
            state = (byte == UBX_SYNC1) ? S_SYNC2 : S_SYNC1;
            break;
        case S_SYNC2:
            state = (byte == UBX_SYNC2) ? S_CLASS : S_SYNC1;
            break;
        case S_CLASS:
            cls = byte;
            state = S_ID;
            break;
        case S_ID:
            id = byte;
            state = S_LEN1;
            break;
        case S_LEN1:
            plen = byte;
            state = S_LEN2;
            break;
        case S_LEN2:
            plen |= (uint16_t)byte << 8;
            pi = 0;
            if (plen > sizeof(payload)) {
                state = S_SYNC1;
            } else if (plen == 0) {
                state = S_CK_A;
            } else {
                state = S_PAYLOAD;
            }
            break;
        case S_PAYLOAD:
            payload[pi++] = byte;
            if (pi >= plen) {
                state = S_CK_A;
            }
            break;
        case S_CK_A:
            ck_a = byte;
            state = S_CK_B;
            break;
        case S_CK_B:
            ck_b = byte;
            {
                uint8_t exp_a = 0;
                uint8_t exp_b = 0;
                uint8_t hdr[4] = {cls, id, (uint8_t)(plen & 0xFF), (uint8_t)(plen >> 8)};
                ubx_checksum(hdr, 4, &exp_a, &exp_b);
                for (uint16_t i = 0; i < plen; i++) {
                    exp_a = (uint8_t)(exp_a + payload[i]);
                    exp_b = (uint8_t)(exp_b + exp_a);
                }
                if (ck_a == exp_a && ck_b == exp_b) {
                    handle_ubx_frame(cls, id, payload, plen);
                }
            }
            state = S_SYNC1;
            break;
        }
    }
}

esp_err_t ubx_comm_init(void)
{
    s_gnss_mutex = xSemaphoreCreateMutex();

    uart_config_t cfg = {
        .baud_rate = GNSS_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(GNSS_UART_NUM, GNSS_UART_BUF_SIZE, GNSS_UART_BUF_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GNSS_UART_NUM, &cfg));
#if GNSS_UART_SWAP_TX_RX
    ESP_ERROR_CHECK(uart_set_pin(GNSS_UART_NUM, GNSS_UART_RX_PIN, GNSS_UART_TX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART%d init (SWAP) TX=%d RX=%d @ %d", GNSS_UART_NUM, GNSS_UART_RX_PIN, GNSS_UART_TX_PIN, GNSS_UART_BAUD);
#else
    ESP_ERROR_CHECK(uart_set_pin(GNSS_UART_NUM, GNSS_UART_TX_PIN, GNSS_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART%d init TX=%d RX=%d @ %d", GNSS_UART_NUM, GNSS_UART_TX_PIN, GNSS_UART_RX_PIN, GNSS_UART_BAUD);
#endif
    return ESP_OK;
}

static bool uart_read_byte_timeout(uint8_t *byte, int timeout_ms)
{
    int chunk_ms = timeout_ms > UART_READ_CHUNK_MS ? UART_READ_CHUNK_MS : timeout_ms;
    if (chunk_ms <= 0) {
        return false;
    }
    return uart_read_bytes(GNSS_UART_NUM, byte, 1, pdMS_TO_TICKS(chunk_ms)) == 1;
}

static void probe_log_rx_stats(const char *prefix, uint32_t total, uint32_t other, uint32_t invalid_ubx,
                               const uint8_t *other_sample, size_t other_sample_len)
{
    if (other_sample_len > 0) {
        char hex[(UBX_PROBE_OTHER_SAMPLE_MAX * 3) + 1];
        size_t pos = 0;
        for (size_t i = 0; i < other_sample_len && pos + 3 < sizeof(hex); i++) {
            pos += (size_t)snprintf(hex + pos, sizeof(hex) - pos, "%02X ", other_sample[i]);
        }
        ESP_LOGI(TAG, "%s UART RX: total=%lu other=%lu invalid_ubx=%lu other_sample=%s", prefix,
                 (unsigned long)total, (unsigned long)other, (unsigned long)invalid_ubx, hex);
    } else {
        ESP_LOGI(TAG, "%s UART RX: total=%lu other=%lu invalid_ubx=%lu", prefix, (unsigned long)total,
                 (unsigned long)other, (unsigned long)invalid_ubx);
    }
}

static esp_err_t ubx_wait_valid_frame(int timeout_ms)
{
    enum { S_SYNC1, S_SYNC2, S_CLASS, S_ID, S_LEN1, S_LEN2, S_PAYLOAD, S_CK_A, S_CK_B } state = S_SYNC1;
    uint8_t cls = 0;
    uint8_t id = 0;
    uint16_t plen = 0;
    uint16_t pi = 0;
    uint8_t payload[256];
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    uint32_t total_bytes = 0;
    uint32_t other_bytes = 0;
    uint32_t invalid_ubx = 0;
    uint8_t other_sample[UBX_PROBE_OTHER_SAMPLE_MAX];
    size_t other_sample_len = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    int64_t last_log_us = esp_timer_get_time();

    while (esp_timer_get_time() < deadline) {
        int64_t now = esp_timer_get_time();
        if (now - last_log_us >= (int64_t)UBX_PROBE_LOG_INTERVAL_MS * 1000) {
            size_t buffered = 0;
            uart_get_buffered_data_len(GNSS_UART_NUM, &buffered);
            probe_log_rx_stats("Probe wait", total_bytes, other_bytes, invalid_ubx, other_sample, other_sample_len);
            if (buffered > 0) {
                ESP_LOGI(TAG, "UART driver buffer: %u bytes pending", (unsigned)buffered);
            }
            last_log_us = now;
        }

        uint8_t byte = 0;
        int remaining_ms = (int)((deadline - now) / 1000);
        if (remaining_ms <= 0) {
            break;
        }
        if (!uart_read_byte_timeout(&byte, remaining_ms)) {
            continue;
        }

        total_bytes++;

        if (state == S_SYNC1 && byte != UBX_SYNC1) {
            other_bytes++;
            if (other_sample_len < UBX_PROBE_OTHER_SAMPLE_MAX) {
                other_sample[other_sample_len++] = byte;
            }
        }

        switch (state) {
        case S_SYNC1:
            state = (byte == UBX_SYNC1) ? S_SYNC2 : S_SYNC1;
            break;
        case S_SYNC2:
            if (byte != UBX_SYNC2) {
                if (byte != UBX_SYNC1) {
                    other_bytes++;
                    if (other_sample_len < UBX_PROBE_OTHER_SAMPLE_MAX) {
                        other_sample[other_sample_len++] = byte;
                    }
                }
                state = (byte == UBX_SYNC1) ? S_SYNC2 : S_SYNC1;
            } else {
                state = S_CLASS;
            }
            break;
        case S_CLASS:
            cls = byte;
            state = S_ID;
            break;
        case S_ID:
            id = byte;
            state = S_LEN1;
            break;
        case S_LEN1:
            plen = byte;
            state = S_LEN2;
            break;
        case S_LEN2:
            plen |= (uint16_t)byte << 8;
            pi = 0;
            if (plen > sizeof(payload)) {
                invalid_ubx++;
                state = S_SYNC1;
            } else if (plen == 0) {
                state = S_CK_A;
            } else {
                state = S_PAYLOAD;
            }
            break;
        case S_PAYLOAD:
            payload[pi++] = byte;
            if (pi >= plen) {
                state = S_CK_A;
            }
            break;
        case S_CK_A:
            ck_a = byte;
            state = S_CK_B;
            break;
        case S_CK_B:
            ck_b = byte;
            {
                uint8_t exp_a = 0;
                uint8_t exp_b = 0;
                uint8_t hdr[4] = {cls, id, (uint8_t)(plen & 0xFF), (uint8_t)(plen >> 8)};
                ubx_checksum(hdr, 4, &exp_a, &exp_b);
                for (uint16_t i = 0; i < plen; i++) {
                    exp_a = (uint8_t)(exp_a + payload[i]);
                    exp_b = (uint8_t)(exp_b + exp_a);
                }
                if (ck_a == exp_a && ck_b == exp_b) {
                    ESP_LOGI(TAG, "UBX frame received (class=0x%02X id=0x%02X len=%u)", cls, id, plen);
                    probe_log_rx_stats("Probe done", total_bytes, other_bytes, invalid_ubx, other_sample,
                                       other_sample_len);
                    return ESP_OK;
                }
                invalid_ubx++;
            }
            state = S_SYNC1;
            break;
        }
    }

    probe_log_rx_stats("Probe timeout", total_bytes, other_bytes, invalid_ubx, other_sample, other_sample_len);
    return ESP_ERR_TIMEOUT;
}

static void vendor_send_enable_output(void)
{
    int written = uart_write_bytes(GNSS_UART_NUM, (const char *)VENDOR_CMD_ENABLE_PVT_SAT_HPPOLLH,
                                   sizeof(VENDOR_CMD_ENABLE_PVT_SAT_HPPOLLH));
    ESP_LOGI(TAG, "Sent vendor enable PVT+SAT+HPPOLLH (%d/%u bytes)", written,
             (unsigned)sizeof(VENDOR_CMD_ENABLE_PVT_SAT_HPPOLLH));
}

esp_err_t ubx_comm_probe(void)
{
    vTaskDelay(pdMS_TO_TICKS(GNSS_BOOT_DELAY_MS));
    vendor_send_enable_output();
    ESP_LOGI(TAG, "Waiting for valid UBX frame (up to %d s)...", UBX_PROBE_TIMEOUT_MS / 1000);
    esp_err_t err = ubx_wait_valid_frame(UBX_PROBE_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No valid UBX on UART (TX=%d RX=%d @ %d, swap=%d)", GNSS_UART_TX_PIN, GNSS_UART_RX_PIN,
                 GNSS_UART_BAUD, GNSS_UART_SWAP_TX_RX);
        if (err == ESP_ERR_TIMEOUT) {
            ESP_LOGE(TAG, "Zero RX bytes usually means: no power, wrong pins, or TX/RX not crossed");
            ESP_LOGE(TAG, "Try GNSS_UART_SWAP_TX_RX=1 in hardware_config.h, or verify module TX->ESP RX (GPIO%d)",
                     GNSS_UART_RX_PIN);
        }
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "ZED-F9P detected");
    return ESP_OK;
}

esp_err_t ubx_comm_configure_zed(void)
{
    /* Keep UART protocol setup close to the working Python sample:
     * do not aggressively overwrite the port protocol masks here.
     * That sample only sends the vendor enable command and then streams
     * NMEA/UBX plus RTCM successfully.
     */
    uint8_t cfg_rate[] = {0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00};
    ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_RATE, cfg_rate, sizeof(cfg_rate));
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t cfg_msg_pvt[] = {UBX_CLASS_NAV, UBX_ID_NAV_PVT, 0x01};
    ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_MSG, cfg_msg_pvt, sizeof(cfg_msg_pvt));
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t cfg_msg_hp[] = {UBX_CLASS_NAV, UBX_ID_NAV_HPPOSLLH, 0x01};
    ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_MSG, cfg_msg_hp, sizeof(cfg_msg_hp));
    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "ZED-F9P basic configuration sent (PVT+HPPOSLLH, UART masks unchanged)");
    return ESP_OK;
}

void ubx_comm_start_task(void)
{
    xTaskCreatePinnedToCore(uart_rx_task, "ubx_rx", 4096, NULL, 10, NULL, 0);
}

esp_err_t ubx_comm_inject_rtcm(const uint8_t *data, size_t len)
{
    if (!data || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    int written = uart_write_bytes(GNSS_UART_NUM, (const char *)data, len);
    return written == (int)len ? ESP_OK : ESP_FAIL;
}

gnss_quality_t ubx_comm_get_quality(void)
{
    gnss_quality_t q;
    xSemaphoreTake(s_gnss_mutex, portMAX_DELAY);
    q = s_quality;
    uint32_t age_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) - s_nmea_gga_timestamp_ms;
    if (s_nmea_gga_timestamp_ms > 0 && age_ms < 3000) {
        if (s_nmea_gga_quality == 4) {
            q.valid = true;
            q.fix_type = 3;
            q.carr_soln = 2;
        } else if (s_nmea_gga_quality == 5 && q.carr_soln < 1) {
            q.valid = true;
            q.fix_type = 3;
            q.carr_soln = 1;
        } else if (s_nmea_gga_quality >= 1 && q.fix_type < 3) {
            q.valid = true;
            q.fix_type = 3;
        }
        if (s_nmea_gga_num_sv > 0) {
            q.num_sv = s_nmea_gga_num_sv;
        }
        if (s_nmea_gga_hdop > 0.0f) {
            q.p_dop = s_nmea_gga_hdop;
        }
        q.timestamp_ms = s_nmea_gga_timestamp_ms;
    }
    xSemaphoreGive(s_gnss_mutex);
    return q;
}

bool ubx_comm_hp_active(void)
{
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    xSemaphoreTake(s_gnss_mutex, portMAX_DELAY);
    bool active = hp_data_fresh(now_ms);
    xSemaphoreGive(s_gnss_mutex);
    return active;
}

bool ubx_comm_get_latest_gga(char *buf, size_t buf_len)
{
    if (!buf || buf_len == 0) {
        return false;
    }
    xSemaphoreTake(s_gnss_mutex, portMAX_DELAY);
    bool ok = s_nmea_gga_line[0] != '\0';
    if (ok) {
        strncpy(buf, s_nmea_gga_line, buf_len - 1);
        buf[buf_len - 1] = '\0';
    } else if (s_gga_line[0] != '\0' &&
               (s_quality.valid || (fabs(s_quality.pos.lat_deg) > 0.1 && fabs(s_quality.pos.lon_deg) > 0.1))) {
        ok = true;
        strncpy(buf, s_gga_line, buf_len - 1);
        buf[buf_len - 1] = '\0';
    }
    xSemaphoreGive(s_gnss_mutex);
    return ok;
}

uint8_t ubx_comm_get_msg_stats(ubx_msg_stat_t *out, uint8_t max_out)
{
    if (!out || max_out == 0) {
        return 0;
    }

    xSemaphoreTake(s_gnss_mutex, portMAX_DELAY);
    uint8_t count = 0;
    for (int i = 0; i < DGPS_MAX_UBX_MSG_STATS && count < max_out; i++) {
        if (!s_msg_stats[i].active) {
            continue;
        }
        out[count++] = s_msg_stats[i];
    }
    xSemaphoreGive(s_gnss_mutex);

    for (uint8_t i = 0; i < count; i++) {
        for (uint8_t j = i + 1; j < count; j++) {
            if (out[j].count > out[i].count) {
                ubx_msg_stat_t tmp = out[i];
                out[i] = out[j];
                out[j] = tmp;
            }
        }
    }
    return count;
}

void ubx_comm_set_raw_callback(ubx_raw_cb_t cb, void *user_data)
{
    s_raw_cb = cb;
    s_raw_user = user_data;
}
