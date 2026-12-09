#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "data_logger.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "geoid.h"
#include "hardware_config.h"
#include "imu_handler.h"
#include "ntrip_client.h"
#include "nvs_store.h"
#include "status_led.h"
#include "survey_logic.h"
#include "ubx_comm.h"
#include "wifi_manager.h"
#include "ws_server.h"

static const char *TAG = "main";

static void halt_missing_hardware(const char *module, esp_err_t err)
{
    ESP_LOGE(TAG, "FATAL: %s not accessible (%s) — system halted", module, esp_err_to_name(err));
    while (true) {
        status_led_blink(STATUS_LED_ERROR, 150, 150, 4);
        vTaskDelay(pdMS_TO_TICKS(1000));
        ESP_LOGE(TAG, "Fix %s wiring/power and reboot", module);
    }
}

static esp_err_t require_hardware(esp_err_t err, const char *module)
{
    if (err != ESP_OK) {
        halt_missing_hardware(module, err);
    }
    return err;
}

static void ws_command_handler(const char *json, void *user_data)
{
    (void)user_data;
    if (!json) {
        return;
    }

    cJSON *root = cJSON_Parse(json);
    if (!root) {
        return;
    }

    cJSON *cmd = cJSON_GetObjectItem(root, "cmd");
    if (cJSON_IsString(cmd) && strcmp(cmd->valuestring, "set_imu_upright_ref") == 0) {
        rover_snapshot_t snap = survey_logic_get_snapshot();
        if (snap.survey_state == SURVEY_STATE_OCCUPYING || snap.survey_state == SURVEY_STATE_QC) {
            ws_server_send_event("imu_upright_set", "{\"ok\":false,\"reason\":\"capture in progress\"}");
        } else {
            imu_handler_handle_command(json);
        }
        cJSON_Delete(root);
        return;
    }

    if (cJSON_IsString(cmd) && strcmp(cmd->valuestring, "save_imu_cal") == 0) {
        imu_handler_handle_command(json);
        cJSON_Delete(root);
        return;
    }

    cJSON_Delete(root);
    survey_logic_handle_command(json);
}

static void ubx_raw_forwarder(const uint8_t *data, size_t len, void *user_data)
{
    (void)user_data;
    if (data_logger_is_ready()) {
        data_logger_write_raw(data, len);
    }
}

static void telemetry_task(void *arg)
{
    (void)arg;
    while (true) {
        rover_snapshot_t snap = survey_logic_get_snapshot();
        ws_server_broadcast_snapshot(&snap);
        vTaskDelay(pdMS_TO_TICKS(WS_TELEMETRY_PERIOD_MS));
    }
}

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_SW: return "software reset";
    case ESP_RST_PANIC: return "PANIC (crash)";
    case ESP_RST_INT_WDT: return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT: return "other watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT (power dip)";
    case ESP_RST_SDIO: return "SDIO";
    default: return "unknown";
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "DGPS RTK Rover boot");
    esp_reset_reason_t rr = esp_reset_reason();
    if (rr == ESP_RST_PANIC || rr == ESP_RST_BROWNOUT || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT ||
        rr == ESP_RST_WDT) {
        ESP_LOGE(TAG, "*** previous reset was abnormal: %s ***", reset_reason_str(rr));
    } else {
        ESP_LOGI(TAG, "reset reason: %s", reset_reason_str(rr));
    }
    ESP_ERROR_CHECK(status_led_init());
    status_led_set_color(STATUS_LED_INIT);
    status_led_blink(STATUS_LED_INIT, 120, 120, 2);
    status_led_set_color(STATUS_LED_INIT);

    ESP_ERROR_CHECK(dgps_nvs_init());
    ESP_ERROR_CHECK(geoid_init());
    status_led_blink(STATUS_LED_INIT, 80, 80, 1);
    status_led_set_color(STATUS_LED_INIT);

    ESP_LOGI(TAG, "Checking gyro (BNO055)...");
    require_hardware(imu_handler_init(), "BNO055 gyro");
    status_led_blink(STATUS_LED_INIT, 80, 80, 1);
    status_led_set_color(STATUS_LED_INIT);

    ESP_LOGI(TAG, "Checking RTK module (ZED-F9P)...");
    ESP_ERROR_CHECK(ubx_comm_init());
    require_hardware(ubx_comm_probe(), "ZED-F9P RTK module");
    status_led_blink(STATUS_LED_INIT, 80, 80, 1);
    status_led_set_color(STATUS_LED_INIT);

    ESP_ERROR_CHECK(data_logger_init());
    status_led_set_color(STATUS_LED_WIFI);
    ESP_ERROR_CHECK(wifi_manager_init());
    status_led_blink(STATUS_LED_WIFI, 80, 80, 1);
    status_led_set_color(STATUS_LED_INIT);

    ESP_ERROR_CHECK(ubx_comm_configure_zed());
    ubx_comm_set_raw_callback(ubx_raw_forwarder, NULL);
    ubx_comm_start_task();
    imu_handler_start_task();
    ESP_ERROR_CHECK(survey_logic_init());
    survey_logic_start_task();
    ESP_ERROR_CHECK(ws_server_start(ws_command_handler, NULL));
    ESP_ERROR_CHECK(ntrip_client_start());

    xTaskCreatePinnedToCore(telemetry_task, "telemetry", 8192, NULL, 5, NULL, 1);

    status_led_set_color(STATUS_LED_READY);
    ESP_LOGI(TAG, "System ready");
    ESP_LOGI(TAG, "IP: %s", wifi_manager_get_ip());
    ESP_LOGI(TAG, "WebSocket: ws://%s.local:%d/ws or ws://%s:%d/ws", MDNS_HOSTNAME, WS_SERVER_PORT,
             wifi_manager_get_ip(), WS_SERVER_PORT);
}
