#include "ws_server.h"

#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "geoid.h"
#include "hardware_config.h"

static const char *TAG = "ws";

static httpd_handle_t s_server;
static ws_command_cb_t s_cmd_cb;
static void *s_cmd_user;
static SemaphoreHandle_t s_clients_mutex;
static int s_fd_clients[4];
static int s_client_count;

static void client_add(int fd)
{
    xSemaphoreTake(s_clients_mutex, portMAX_DELAY);
    if (s_client_count < (int)(sizeof(s_fd_clients) / sizeof(s_fd_clients[0]))) {
        s_fd_clients[s_client_count++] = fd;
    }
    xSemaphoreGive(s_clients_mutex);
}

static void client_remove(int fd)
{
    xSemaphoreTake(s_clients_mutex, portMAX_DELAY);
    for (int i = 0; i < s_client_count; i++) {
        if (s_fd_clients[i] == fd) {
            s_fd_clients[i] = s_fd_clients[s_client_count - 1];
            s_client_count--;
            break;
        }
    }
    xSemaphoreGive(s_clients_mutex);
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        int fd = httpd_req_to_sockfd(req);
        client_add(fd);
        ESP_LOGI(TAG, "client connected (fd=%d)", fd);
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt = {0};
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;

    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK) {
        return ret;
    }

    if (ws_pkt.len == 0) {
        return ESP_OK;
    }

    uint8_t *buf = calloc(1, ws_pkt.len + 1);
    if (!buf) {
        return ESP_ERR_NO_MEM;
    }
    ws_pkt.payload = buf;
    ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
    if (ret == ESP_OK && s_cmd_cb) {
        s_cmd_cb((const char *)buf, s_cmd_user);
    }
    free(buf);
    return ret;
}

static void ws_close_fd(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    client_remove(sockfd);
    ESP_LOGI(TAG, "client disconnected (fd=%d)", sockfd);
}

static const char *survey_state_str(survey_state_t state)
{
    switch (state) {
    case SURVEY_STATE_IDLE:
        return "idle";
    case SURVEY_STATE_ARMED:
        return "armed";
    case SURVEY_STATE_OCCUPYING:
        return "occupying";
    case SURVEY_STATE_QC:
        return "qc";
    case SURVEY_STATE_RECORDED:
        return "recorded";
    case SURVEY_STATE_REJECTED:
        return "rejected";
    default:
        return "unknown";
    }
}

void ws_server_broadcast_snapshot(const rover_snapshot_t *snap)
{
    if (!snap || !s_server) {
        return;
    }

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "type", "telemetry");
    cJSON_AddNumberToObject(root, "ts", (double)esp_timer_get_time() / 1000000.0);

    cJSON *gnss = cJSON_AddObjectToObject(root, "gnss");
    cJSON_AddNumberToObject(gnss, "lat", snap->gnss.pos.lat_deg);
    cJSON_AddNumberToObject(gnss, "lon", snap->gnss.pos.lon_deg);
    cJSON_AddNumberToObject(gnss, "h_msl", snap->gnss.pos.h_msl_m);
    cJSON_AddNumberToObject(gnss, "h_ell", snap->gnss.pos.h_ell_m);
    geoid_status_t gst = geoid_get_status();
    cJSON_AddNumberToObject(gnss, "geoid_sep", gst.n_applied_m);
    cJSON_AddNumberToObject(gnss, "geoid_sep_gnss", gst.n_gnss_m);
    cJSON_AddStringToObject(gnss, "geoid_source", gst.source == GEOID_SRC_MANUAL ? "manual" : "gnss");
    cJSON_AddBoolToObject(gnss, "geoid_weak", gst.gnss_geoid_weak);
    cJSON_AddBoolToObject(gnss, "geoid_manual", gst.manual_enabled);
    cJSON_AddBoolToObject(gnss, "hp_active", snap->hp_active);
    cJSON_AddNumberToObject(gnss, "carrSoln", snap->gnss.carr_soln);
    cJSON_AddNumberToObject(gnss, "numSV", snap->gnss.num_sv);
    cJSON_AddNumberToObject(gnss, "pDOP", snap->gnss.p_dop);
    cJSON_AddNumberToObject(gnss, "hAcc_m", snap->gnss.h_acc_m);
    cJSON_AddNumberToObject(gnss, "vAcc_m", snap->gnss.v_acc_m);
    cJSON_AddNumberToObject(gnss, "diffAge_s", snap->gnss.diff_age_s);
    cJSON_AddNumberToObject(gnss, "fixType", snap->gnss.fix_type);
    cJSON_AddBoolToObject(gnss, "valid", snap->gnss.valid);
    cJSON *ubx = cJSON_AddArrayToObject(gnss, "ubx_msgs");
    for (uint8_t i = 0; i < snap->ubx_msg_count; i++) {
        cJSON *msg = cJSON_CreateObject();
        cJSON_AddStringToObject(msg, "name", snap->ubx_msgs[i].name);
        cJSON_AddNumberToObject(msg, "cls", snap->ubx_msgs[i].cls);
        cJSON_AddNumberToObject(msg, "id", snap->ubx_msgs[i].id);
        cJSON_AddNumberToObject(msg, "count", snap->ubx_msgs[i].count);
        cJSON_AddNumberToObject(msg, "freq_hz", snap->ubx_msgs[i].freq_hz);
        cJSON_AddItemToArray(ubx, msg);
    }

    cJSON *ntrip = cJSON_AddObjectToObject(root, "ntrip");
    cJSON_AddBoolToObject(ntrip, "connected", snap->ntrip.connected);
    cJSON_AddNumberToObject(ntrip, "bytes_rx", snap->ntrip.bytes_rx);
    cJSON_AddNumberToObject(ntrip, "last_gga_age_s", snap->ntrip.last_gga_age_s);
    cJSON_AddNumberToObject(ntrip, "correction_age_s", snap->ntrip.correction_age_s);
    cJSON_AddStringToObject(ntrip, "mountpoint", snap->ntrip.mountpoint);

    cJSON *imu = cJSON_AddObjectToObject(root, "imu");
    cJSON_AddNumberToObject(imu, "roll", snap->imu.roll_deg);
    cJSON_AddNumberToObject(imu, "pitch", snap->imu.pitch_deg);
    cJSON_AddNumberToObject(imu, "yaw", snap->imu.yaw_deg);
    cJSON_AddNumberToObject(imu, "tilt_deg", snap->imu.tilt_deg);
    cJSON_AddNumberToObject(imu, "quat_w", snap->imu.quat_w);
    cJSON_AddNumberToObject(imu, "quat_x", snap->imu.quat_x);
    cJSON_AddNumberToObject(imu, "quat_y", snap->imu.quat_y);
    cJSON_AddNumberToObject(imu, "quat_z", snap->imu.quat_z);
    cJSON_AddBoolToObject(imu, "valid", snap->imu.valid);

    cJSON *cal = cJSON_AddObjectToObject(imu, "cal");
    cJSON_AddNumberToObject(cal, "sys", snap->imu_cal.sys);
    cJSON_AddNumberToObject(cal, "gyro", snap->imu_cal.gyro);
    cJSON_AddNumberToObject(cal, "accel", snap->imu_cal.accel);
    cJSON_AddNumberToObject(cal, "mag", snap->imu_cal.mag);
    cJSON_AddBoolToObject(cal, "upright_ref_set", snap->imu_cal.upright_ref_set);
    cJSON_AddBoolToObject(cal, "mag_cal_ok", snap->imu_cal.mag_cal_ok);

    cJSON *survey = cJSON_AddObjectToObject(root, "survey");
    cJSON_AddStringToObject(survey, "state", survey_state_str(snap->survey_state));
    cJSON_AddNumberToObject(survey, "occupation_pct", snap->occupation_pct);
    cJSON_AddStringToObject(survey, "last_qc", snap->last_qc);
    cJSON_AddNumberToObject(survey, "session_points", snap->session_point_count);
    cJSON_AddNumberToObject(survey, "capture_samples", snap->capture_samples);
    cJSON_AddNumberToObject(survey, "capture_bad_samples", snap->capture_bad_samples);
    cJSON_AddNumberToObject(survey, "capture_horiz_std_m", snap->capture_horiz_std_m);
    cJSON_AddNumberToObject(survey, "capture_vert_std_m", snap->capture_vert_std_m);
    cJSON_AddNumberToObject(survey, "capture_comp_horiz_std_m", snap->capture_comp_horiz_std_m);
    cJSON_AddBoolToObject(survey, "capture_live_ok", snap->capture_live_ok);
    cJSON_AddNumberToObject(survey, "rtk_ready_age_s", snap->rtk_ready_age_s);
    cJSON_AddNumberToObject(survey, "min_rtk_fixed_s", snap->min_rtk_fixed_s);
    cJSON_AddBoolToObject(survey, "capture_ready", snap->capture_ready);
    cJSON_AddBoolToObject(survey, "capture_converging", snap->capture_converging);
    cJSON_AddNumberToObject(survey, "capture_restarts", snap->capture_restarts);
    cJSON_AddNumberToObject(survey, "max_occupation_s", snap->max_occupation_s);
    cJSON_AddStringToObject(survey, "mode", snap->mode == SURVEY_MODE_CONTROL ? "control" : "topo");
    const char *phase = "idle";
    switch (snap->phase) {
    case SURVEY_PHASE_OCC1:
        phase = "occ1";
        break;
    case SURVEY_PHASE_AWAIT_REINIT:
        phase = "await_reinit";
        break;
    case SURVEY_PHASE_OCC2:
        phase = "occ2";
        break;
    default:
        break;
    }
    cJSON_AddStringToObject(survey, "phase", phase);
    cJSON_AddStringToObject(survey, "pending_point_id", snap->pending_point_id);
    cJSON_AddNumberToObject(survey, "pair_delta_m", snap->pair_delta_m);

    cJSON *comp = cJSON_AddObjectToObject(root, "compensated");
    cJSON_AddNumberToObject(comp, "lat", snap->compensated.lat_deg);
    cJSON_AddNumberToObject(comp, "lon", snap->compensated.lon_deg);
    cJSON_AddNumberToObject(comp, "h_msl", snap->compensated.h_msl_m);
    cJSON_AddNumberToObject(comp, "h_ell", snap->compensated.h_ell_m);
    cJSON_AddNumberToObject(comp, "geoid_sep",
                            snap->compensated.valid ? (snap->compensated.h_ell_m - snap->compensated.h_msl_m)
                                                    : gst.n_applied_m);
    cJSON_AddBoolToObject(comp, "valid", snap->compensated.valid);

    char *text = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!text) {
        return;
    }

    httpd_ws_frame_t frame = {
        .final = true,
        .fragmented = false,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)text,
        .len = strlen(text),
    };

    xSemaphoreTake(s_clients_mutex, portMAX_DELAY);
    for (int i = 0; i < s_client_count; i++) {
        httpd_ws_send_frame_async(s_server, s_fd_clients[i], &frame);
    }
    xSemaphoreGive(s_clients_mutex);

    free(text);
}

void ws_server_send_event(const char *event_type, const char *json_payload)
{
    if (!s_server || !event_type) {
        return;
    }

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "type", event_type);
    if (json_payload) {
        cJSON *payload = cJSON_Parse(json_payload);
        if (payload) {
            cJSON_AddItemToObject(root, "data", payload);
        }
    }

    char *text = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!text) {
        return;
    }

    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)text,
        .len = strlen(text),
    };

    xSemaphoreTake(s_clients_mutex, portMAX_DELAY);
    for (int i = 0; i < s_client_count; i++) {
        httpd_ws_send_frame_async(s_server, s_fd_clients[i], &frame);
    }
    xSemaphoreGive(s_clients_mutex);
    free(text);
}

int ws_server_client_count(void)
{
    return s_client_count;
}

esp_err_t ws_server_start(ws_command_cb_t cmd_cb, void *user_data)
{
    s_cmd_cb = cmd_cb;
    s_cmd_user = user_data;
    s_clients_mutex = xSemaphoreCreateMutex();

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = WS_SERVER_PORT;
    /* Command handlers (capture, get_points cJSON build) run on this task; the
     * 4 KB default stack is too tight with %f printf and JSON serialization. */
    config.stack_size = 8192;
    config.max_open_sockets = 5;
    config.lru_purge_enable = true;
    config.close_fn = ws_close_fd;

    ESP_ERROR_CHECK(httpd_start(&s_server, &config));

    httpd_uri_t ws_uri = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_handler,
        .is_websocket = true,
        .handle_ws_control_frames = true,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(s_server, &ws_uri));

    ESP_LOGI(TAG, "WebSocket server on port %d, uri /ws", WS_SERVER_PORT);
    return ESP_OK;
}
