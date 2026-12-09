#pragma once

#include "dgps_types.h"
#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>

esp_err_t data_logger_init(void);
bool data_logger_is_ready(void);
esp_err_t data_logger_record_point(const survey_point_t *point);
esp_err_t data_logger_write_raw(const uint8_t *data, size_t len);
esp_err_t data_logger_export_session(void);
const char *data_logger_session_path(void);

/* Persist full session point array as session_points.json (reload source of truth). */
esp_err_t data_logger_save_session_points(const survey_point_t *points, uint32_t count);
/* Load most recent session_points.json from SD into out[]; returns count loaded. */
uint32_t data_logger_load_session_points(survey_point_t *out, uint32_t max_out);
