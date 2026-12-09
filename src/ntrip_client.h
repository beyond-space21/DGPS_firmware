#pragma once

#include "dgps_types.h"
#include "esp_err.h"

esp_err_t ntrip_client_start(void);
void ntrip_client_stop(void);
ntrip_status_t ntrip_client_get_status(void);
void ntrip_client_update_diff_age(float age_s);
