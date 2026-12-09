#pragma once

#include "dgps_types.h"
#include "esp_err.h"

esp_err_t survey_logic_init(void);
void survey_logic_start_task(void);
void survey_logic_handle_command(const char *json);
rover_snapshot_t survey_logic_get_snapshot(void);
gnss_quality_t getCurrentQuality(void);
gnss_position_t computeTiltCompensatedPoint(float hi_m);
esp_err_t capturePoint(const char *point_id, float hi_m);
void survey_logic_on_button_press(void);
uint32_t survey_logic_get_point_count(void);
const survey_point_t *survey_logic_get_points(void);
