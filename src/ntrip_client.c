#include "ntrip_client.h"

#include <stdio.h>
#include <string.h>

#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"
#include "secrets.h"
#include "ubx_comm.h"

#if defined(NTRIP_USE_HTTPS) && NTRIP_USE_HTTPS
#include "esp_crt_bundle.h"
#endif

static const char *TAG = "ntrip";

#ifndef NTRIP_USE_HTTPS
#define NTRIP_USE_HTTPS 0
#endif

#ifndef NTRIP_GGA_PERIOD_MS
#define NTRIP_GGA_PERIOD_MS 2000
#endif

#ifndef NTRIP_RECONNECT_MS
#define NTRIP_RECONNECT_MS 5000
#endif

#ifndef NTRIP_STALL_MS
#define NTRIP_STALL_MS 30000
#endif

static TaskHandle_t s_task;
static bool s_running;
static SemaphoreHandle_t s_status_mutex;
static ntrip_status_t s_status;
static int64_t s_last_byte_us;
static int64_t s_last_gga_us;

static void update_correction_age(void)
{
    if (s_last_byte_us > 0) {
        s_status.correction_age_s = (float)(esp_timer_get_time() - s_last_byte_us) / 1000000.0f;
    }
}

static esp_err_t http_event(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_DISCONNECTED) {
        xSemaphoreTake(s_status_mutex, portMAX_DELAY);
        s_status.connected = false;
        xSemaphoreGive(s_status_mutex);
    }
    return ESP_OK;
}

static bool build_auth_header(char *out, size_t out_len)
{
    char cred[128];
    snprintf(cred, sizeof(cred), "%s:%s", NTRIP_USER, NTRIP_PASSWORD);

    unsigned char b64[128];
    size_t olen = 0;
    int ret = mbedtls_base64_encode(b64, sizeof(b64), &olen, (const unsigned char *)cred, strlen(cred));
    if (ret != 0 || olen == 0 || olen + 7 >= out_len) {
        ESP_LOGE(TAG, "base64 auth encode failed (%d)", ret);
        return false;
    }
    snprintf(out, out_len, "Basic %.*s", (int)olen, b64);
    return true;
}

static bool send_gga(esp_http_client_handle_t client)
{
    char gga[160];
    if (!ubx_comm_get_latest_gga(gga, sizeof(gga))) {
        ESP_LOGW(TAG, "no GGA available yet — VRS may not stream until GNSS has a position");
        return false;
    }

    char req[192];
    int n = snprintf(req, sizeof(req), "%s\r\n", gga);
    if (n <= 0 || n >= (int)sizeof(req)) {
        return false;
    }

    int w = esp_http_client_write(client, req, n);
    if (w < 0) {
        ESP_LOGW(TAG, "GGA write failed");
        return false;
    }

    s_last_gga_us = esp_timer_get_time();
    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    s_status.last_gga_age_s = 0;
    xSemaphoreGive(s_status_mutex);
    ESP_LOGI(TAG, "sent GGA (%d bytes)", w);
    return true;
}

static bool ntrip_session(const char *mountpoint)
{
    char url[160];
#if NTRIP_USE_HTTPS
    snprintf(url, sizeof(url), "https://%s:%d/%s", NTRIP_HOST, NTRIP_PORT, mountpoint);
#else
    snprintf(url, sizeof(url), "http://%s:%d/%s", NTRIP_HOST, NTRIP_PORT, mountpoint);
#endif

    char auth_hdr[160];
    if (!build_auth_header(auth_hdr, sizeof(auth_hdr))) {
        return false;
    }

    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_GET,
        .event_handler = http_event,
        .timeout_ms = 20000,
        .buffer_size = 4096,
        .buffer_size_tx = 1024,
        .keep_alive_enable = true,
#if NTRIP_USE_HTTPS
        .crt_bundle_attach = esp_crt_bundle_attach,
#endif
    };

    ESP_LOGI(TAG, "connecting %s", url);

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "client init failed");
        return false;
    }

    esp_http_client_set_header(client, "User-Agent", "NTRIP DGPS-Rover/1.0");
    esp_http_client_set_header(client, "Authorization", auth_hdr);
    esp_http_client_set_header(client, "Ntrip-Version", "Ntrip/2.0");
    esp_http_client_set_header(client, "Connection", "close");

    esp_err_t err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "open failed: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        return false;
    }

    int content_length = esp_http_client_fetch_headers(client);
    int status = esp_http_client_get_status_code(client);
    ESP_LOGI(TAG, "HTTP status=%d content_length=%d", status, content_length);
    if (status != 200) {
        ESP_LOGE(TAG, "caster rejected request (HTTP %d)", status);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return false;
    }

    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    strncpy(s_status.mountpoint, mountpoint, sizeof(s_status.mountpoint) - 1);
    s_status.mountpoint[sizeof(s_status.mountpoint) - 1] = '\0';
    s_status.connected = true;
    xSemaphoreGive(s_status_mutex);

    /* VRS/iVRS typically waits for a GGA before sending RTCM. */
    send_gga(client);
    int64_t last_gga_send = esp_timer_get_time();
    s_last_byte_us = 0;

    uint8_t buf[2048];
    while (s_running) {
        int64_t now = esp_timer_get_time();
        if ((now - last_gga_send) > ((int64_t)NTRIP_GGA_PERIOD_MS * 1000LL)) {
            send_gga(client);
            last_gga_send = now;
        }

        int r = esp_http_client_read(client, (char *)buf, sizeof(buf));
        if (r > 0) {
            ubx_comm_inject_rtcm(buf, (size_t)r);
            xSemaphoreTake(s_status_mutex, portMAX_DELAY);
            s_status.bytes_rx += (uint32_t)r;
            s_status.connected = true;
            s_last_byte_us = esp_timer_get_time();
            update_correction_age();
            xSemaphoreGive(s_status_mutex);
            ESP_LOGI(TAG, "RTCM +%d bytes (total=%lu)", r, (unsigned long)s_status.bytes_rx);
        } else if (r < 0) {
            ESP_LOGW(TAG, "read error, reconnecting");
            break;
        } else {
            if (s_last_byte_us > 0 && (now - s_last_byte_us) > ((int64_t)NTRIP_STALL_MS * 1000LL)) {
                ESP_LOGW(TAG, "stall detected (no RTCM for %d ms)", NTRIP_STALL_MS);
                break;
            }
            /* Wait a bit for GGA/position if caster is silent after connect. */
            if (s_last_byte_us == 0 && (now - last_gga_send) > 15000000LL) {
                ESP_LOGW(TAG, "no RTCM yet after connect — retrying with fresh GGA");
                send_gga(client);
                last_gga_send = now;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }

        xSemaphoreTake(s_status_mutex, portMAX_DELAY);
        if (s_last_gga_us > 0) {
            s_status.last_gga_age_s = (float)(now - s_last_gga_us) / 1000000.0f;
        }
        update_correction_age();
        xSemaphoreGive(s_status_mutex);
    }

    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    s_status.connected = false;
    xSemaphoreGive(s_status_mutex);
    return true;
}

static void ntrip_task(void *arg)
{
    (void)arg;
    while (s_running) {
        const char *mp = NTRIP_MOUNTPOINT;
        if (mp[0] == '\0') {
            mp = "IVRS";
        }

        bool ok = ntrip_session(mp);
        if (!ok && NTRIP_MOUNTPOINT_FALLBACK[0] != '\0') {
            ESP_LOGW(TAG, "primary mount failed, trying fallback %s", NTRIP_MOUNTPOINT_FALLBACK);
            ntrip_session(NTRIP_MOUNTPOINT_FALLBACK);
        }

        if (s_running) {
            ESP_LOGW(TAG, "NTRIP session ended, reconnecting in %d ms", NTRIP_RECONNECT_MS);
            vTaskDelay(pdMS_TO_TICKS(NTRIP_RECONNECT_MS));
        }
    }
    vTaskDelete(NULL);
}

esp_err_t ntrip_client_start(void)
{
    if (!s_status_mutex) {
        s_status_mutex = xSemaphoreCreateMutex();
    }
    memset(&s_status, 0, sizeof(s_status));
    strncpy(s_status.mountpoint, NTRIP_MOUNTPOINT, sizeof(s_status.mountpoint) - 1);
    s_running = true;
    xTaskCreatePinnedToCore(ntrip_task, "ntrip", 8192, NULL, 8, &s_task, 0);
    ESP_LOGI(TAG, "NTRIP client started (%s://%s:%d/%s)",
#if NTRIP_USE_HTTPS
             "https",
#else
             "http",
#endif
             NTRIP_HOST, NTRIP_PORT, NTRIP_MOUNTPOINT);
    return ESP_OK;
}

void ntrip_client_stop(void)
{
    s_running = false;
}

ntrip_status_t ntrip_client_get_status(void)
{
    ntrip_status_t st = {0};
    if (!s_status_mutex) {
        return st;
    }
    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    st = s_status;
    xSemaphoreGive(s_status_mutex);
    return st;
}

void ntrip_client_update_diff_age(float age_s)
{
    if (!s_status_mutex) {
        return;
    }
    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    s_status.correction_age_s = age_s;
    xSemaphoreGive(s_status_mutex);
}
