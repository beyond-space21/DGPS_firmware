#pragma once

#include "dgps_types.h"
#include "esp_err.h"

esp_err_t imu_handler_init(void);
void imu_handler_start_task(void);
imu_attitude_t imu_handler_get_attitude(void);
imu_calibration_t imu_handler_get_calibration(void);
gnss_position_t imu_handler_compensate(const gnss_position_t *antenna, float hi_m);
/* Same as compensate(), but uses a caller-supplied attitude (e.g. occupation EMA). */
gnss_position_t imu_handler_compensate_with_attitude(const gnss_position_t *antenna, float hi_m,
                                                     const imu_attitude_t *att);
void imu_handler_handle_command(const char *json);
