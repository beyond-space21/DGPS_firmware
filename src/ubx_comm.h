#pragma once

#include "dgps_types.h"
#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>

typedef void (*ubx_raw_cb_t)(const uint8_t *data, size_t len, void *user_data);

esp_err_t ubx_comm_init(void);
esp_err_t ubx_comm_probe(void);
esp_err_t ubx_comm_configure_zed(void);
void ubx_comm_start_task(void);
esp_err_t ubx_comm_inject_rtcm(const uint8_t *data, size_t len);
gnss_quality_t ubx_comm_get_quality(void);
bool ubx_comm_hp_active(void);
bool ubx_comm_get_latest_gga(char *buf, size_t buf_len);
uint8_t ubx_comm_get_msg_stats(ubx_msg_stat_t *out, uint8_t max_out);
void ubx_comm_set_raw_callback(ubx_raw_cb_t cb, void *user_data);
