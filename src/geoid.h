#pragma once

#include "dgps_types.h"
#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    GEOID_SRC_GNSS = 0,
    GEOID_SRC_MANUAL = 1,
} geoid_source_t;

typedef struct {
    double n_gnss_m;     /* N from receiver = h − H_gnss */
    double n_applied_m;  /* N used for H = h − N */
    geoid_source_t source;
    bool gnss_geoid_weak; /* |N_gnss| too small — typical clone with no geoid model */
    bool manual_enabled;
} geoid_status_t;

esp_err_t geoid_init(void);

/** Enable manual geoid undulation N (meters). H = h − N. */
esp_err_t geoid_set_manual(bool enable, double n_m);

/** Calibrate N from a known orthometric height at the current antenna: N = h − H_known. */
esp_err_t geoid_calibrate_from_known_msl(double h_ell_m, double known_h_msl_m);

geoid_status_t geoid_get_status(void);

/**
 * Rewrite pos->h_msl_m using H = h − N.
 * Leaves h_ell_m unchanged (RTK ellipsoidal height).
 */
geoid_status_t geoid_apply(gnss_position_t *pos);

#ifdef __cplusplus
}
#endif
