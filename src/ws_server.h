#pragma once

#include "dgps_types.h"
#include "esp_err.h"

typedef void (*ws_command_cb_t)(const char *json, void *user_data);

esp_err_t ws_server_start(ws_command_cb_t cmd_cb, void *user_data);
void ws_server_broadcast_snapshot(const rover_snapshot_t *snapshot);
void ws_server_send_event(const char *event_type, const char *json_payload);
int ws_server_client_count(void);
