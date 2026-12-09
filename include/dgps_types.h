#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DGPS_MAX_POINT_ID_LEN 32
#define DGPS_MAX_QC_MSG_LEN 64
#define DGPS_MAX_SESSION_POINTS 64
#define DGPS_MAX_UBX_MSG_STATS 8

typedef enum {
    SURVEY_STATE_IDLE = 0,
    SURVEY_STATE_ARMED,
    SURVEY_STATE_OCCUPYING,
    SURVEY_STATE_QC,
    SURVEY_STATE_RECORDED,
    SURVEY_STATE_REJECTED,
} survey_state_t;

typedef enum {
    SURVEY_MODE_TOPO = 0,
    SURVEY_MODE_CONTROL = 1,
} survey_mode_t;

typedef enum {
    SURVEY_PHASE_IDLE = 0,
    SURVEY_PHASE_OCC1,
    SURVEY_PHASE_AWAIT_REINIT,
    SURVEY_PHASE_OCC2,
} survey_phase_t;

typedef struct {
    double lat_deg;
    double lon_deg;
    double h_msl_m; /* orthometric / sea-level height — primary reported height */
    double h_ell_m; /* ellipsoidal (WGS84) height — used for ECEF geometry */
    bool valid;
} gnss_position_t;

typedef struct {
    gnss_position_t pos;
    uint8_t fix_type;
    uint8_t carr_soln;
    uint8_t num_sv;
    float p_dop;
    float diff_age_s;
    float h_acc_m;
    float v_acc_m;
    uint32_t timestamp_ms;
    bool valid;
} gnss_quality_t;

typedef struct {
    uint8_t sys;
    uint8_t gyro;
    uint8_t accel;
    uint8_t mag;
    bool upright_ref_set;
    bool mag_cal_ok;
} imu_calibration_t;

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float tilt_deg;
    float quat_w;
    float quat_x;
    float quat_y;
    float quat_z;
    bool valid;
} imu_attitude_t;

typedef struct {
    bool connected;
    uint32_t bytes_rx;
    float last_gga_age_s;
    float correction_age_s;
    char mountpoint[48];
} ntrip_status_t;

typedef struct {
    uint8_t cls;
    uint8_t id;
    char name[24];
    uint32_t count;
    float freq_hz;
    bool active;
} ubx_msg_stat_t;

typedef struct {
    uint8_t min_num_sv;
    float max_p_dop;
    float max_diff_age_s;
    float max_tilt_deg;
    float max_h_std_m;
    float max_horiz_std_m;
    float max_h_acc_m;
    float max_v_acc_m;
} survey_qc_t;

typedef struct {
    survey_mode_t mode;
    uint16_t occupation_s;     /* minimum occupation before a point may be stored */
    uint16_t max_occupation_s; /* convergence timeout; reject if sigma target not met */
    uint8_t min_rtk_fixed_s;
    survey_qc_t qc;
    float hi_m;
    bool raw_logging;
    bool require_double_occupation;
    float max_pair_delta_h_m;
    float max_pair_delta_v_m;
} survey_config_t;

typedef struct {
    char point_id[DGPS_MAX_POINT_ID_LEN];
    uint64_t gps_timestamp_ms;
    gnss_position_t antenna;
    gnss_position_t compensated;
    gnss_quality_t quality;
    imu_attitude_t imu;
    float hi_m;
    float horiz_std_m;
    float vert_std_m;
    bool passed_qc;
    char qc_message[DGPS_MAX_QC_MSG_LEN];
    survey_mode_t mode;
    uint8_t occupation_index; /* 1 or 2; 0 = topo single */
    float pair_delta_m;
    float pair_delta_v_m;
    bool accepted;
} survey_point_t;

typedef struct {
    gnss_quality_t gnss;
    gnss_position_t compensated;
    imu_attitude_t imu;
    imu_calibration_t imu_cal;
    ubx_msg_stat_t ubx_msgs[DGPS_MAX_UBX_MSG_STATS];
    uint8_t ubx_msg_count;
    ntrip_status_t ntrip;
    survey_state_t survey_state;
    uint8_t occupation_pct;
    char last_qc[DGPS_MAX_QC_MSG_LEN];
    uint32_t session_point_count;
    uint32_t capture_samples;
    uint32_t capture_bad_samples;
    float capture_horiz_std_m;
    float capture_vert_std_m;
    float capture_comp_horiz_std_m;
    bool capture_live_ok;
    float rtk_ready_age_s;
    uint8_t min_rtk_fixed_s;
    bool capture_ready;
    bool hp_active;
    bool capture_converging;
    uint32_t capture_restarts;
    uint16_t max_occupation_s;
    survey_mode_t mode;
    survey_phase_t phase;
    char pending_point_id[DGPS_MAX_POINT_ID_LEN];
    float pair_delta_m;
} rover_snapshot_t;

#ifdef __cplusplus
}
#endif
