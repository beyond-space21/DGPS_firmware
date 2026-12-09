#include "survey_logic.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "data_logger.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "geoid.h"
#include "hardware_config.h"
#include "imu_handler.h"
#include "ntrip_client.h"
#include "nvs.h"
#include "ubx_comm.h"
#include "ws_server.h"

static const char *TAG = "survey";

#define NVS_NS_SURVEY "survey"
#define NVS_KEY_MODE "mode"

static SemaphoreHandle_t s_mutex;
static survey_config_t s_config;
static survey_state_t s_state = SURVEY_STATE_IDLE;
static survey_phase_t s_phase = SURVEY_PHASE_IDLE;
static survey_point_t s_points[DGPS_MAX_SESSION_POINTS];
static uint32_t s_point_count;
static char s_last_qc[DGPS_MAX_QC_MSG_LEN] = "ok";
static uint8_t s_occupation_pct;
static volatile bool s_button_pending;

static char s_capture_id[DGPS_MAX_POINT_ID_LEN];
static float s_capture_hi;
static int64_t s_capture_start_us;
static uint32_t s_capture_samples;
static uint32_t s_capture_bad_samples;
static uint32_t s_last_epoch_ms;
static double s_sum_lat, s_sum_lon, s_sum_h, s_sum_hell;
static double s_sum_clat, s_sum_clon, s_sum_ch, s_sum_chell;
static bool s_have_ref;
static double s_ref_clat, s_ref_clon, s_ref_ch;
static double s_sum_dclat, s_sum_dclon, s_sum_dch;
static double s_sum_dclat2, s_sum_dclon2, s_sum_dch2;
static float s_live_horiz_std;
static float s_live_vert_std;
static float s_live_comp_horiz_std;
static int64_t s_rtk_ready_since_us;
static bool s_capture_converging;
static uint32_t s_capture_restarts;
static bool s_prev_tip_valid;
static double s_prev_clat, s_prev_clon, s_prev_ch;
static bool s_att_ema_init;
static float s_ema_qw, s_ema_qx, s_ema_qy, s_ema_qz;

/* Control pending occupation 1 */
static bool s_pending_occ1;
static survey_point_t s_pending_point;
static bool s_reinit_saw_nonfixed;
static float s_live_pair_delta_m;

gnss_quality_t getCurrentQuality(void);
static bool capture_readiness_ok(void);
static float rtk_ready_age_s(void);

static void persist_points(void)
{
    data_logger_save_session_points(s_points, s_point_count);
}

static void nvs_save_survey_meta(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS_SURVEY, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, NVS_KEY_MODE, (uint8_t)s_config.mode);
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_load_survey_meta(survey_mode_t *mode)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS_SURVEY, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t v = SURVEY_MODE_CONTROL;
    if (nvs_get_u8(h, NVS_KEY_MODE, &v) == ESP_OK) {
        *mode = (v == SURVEY_MODE_TOPO) ? SURVEY_MODE_TOPO : SURVEY_MODE_CONTROL;
    }
    nvs_close(h);
}

static void apply_survey_mode(survey_mode_t mode)
{
    s_config.mode = mode;
    s_config.qc.min_num_sv = 12;
    s_config.qc.max_diff_age_s = SURVEY_DEFAULT_DIFF_AGE_S;
    s_config.qc.max_tilt_deg = 5.0f;
    s_config.hi_m = s_config.hi_m > 0 ? s_config.hi_m : 1.55f;
    s_config.raw_logging = true;

    if (mode == SURVEY_MODE_TOPO) {
        s_config.occupation_s = SURVEY_TOPO_MIN_OCC_S;
        s_config.max_occupation_s = SURVEY_TOPO_MAX_OCC_S;
        s_config.min_rtk_fixed_s = SURVEY_TOPO_MIN_RTK_S;
        s_config.qc.max_p_dop = SURVEY_TOPO_MAX_PDOP;
        s_config.qc.max_h_acc_m = SURVEY_TOPO_MAX_H_ACC_M;
        s_config.qc.max_v_acc_m = SURVEY_TOPO_MAX_V_ACC_M;
        s_config.qc.max_horiz_std_m = SURVEY_TOPO_MAX_HORIZ_STD_M;
        s_config.qc.max_h_std_m = SURVEY_TOPO_MAX_VERT_STD_M;
        s_config.require_double_occupation = false;
        s_config.max_pair_delta_h_m = 0.0f;
        s_config.max_pair_delta_v_m = 0.0f;
    } else {
        s_config.occupation_s = SURVEY_CTRL_MIN_OCC_S;
        s_config.max_occupation_s = SURVEY_CTRL_MAX_OCC_S;
        s_config.min_rtk_fixed_s = SURVEY_CTRL_MIN_RTK_S;
        s_config.qc.max_p_dop = SURVEY_CTRL_MAX_PDOP;
        s_config.qc.max_h_acc_m = SURVEY_CTRL_MAX_H_ACC_M;
        s_config.qc.max_v_acc_m = SURVEY_CTRL_MAX_V_ACC_M;
        s_config.qc.max_horiz_std_m = SURVEY_CTRL_MAX_HORIZ_STD_M;
        s_config.qc.max_h_std_m = SURVEY_CTRL_MAX_VERT_STD_M;
        s_config.require_double_occupation = true;
        s_config.max_pair_delta_h_m = SURVEY_CTRL_MAX_PAIR_DH_M;
        s_config.max_pair_delta_v_m = SURVEY_CTRL_MAX_PAIR_DV_M;
    }
    nvs_save_survey_meta();
}

static bool sample_qc_ok(const gnss_quality_t *q, const imu_attitude_t *imu)
{
    if (!q->valid || q->carr_soln != 2) {
        return false;
    }
    if (q->num_sv < s_config.qc.min_num_sv) {
        return false;
    }
    if (q->p_dop > s_config.qc.max_p_dop) {
        return false;
    }
    if (q->diff_age_s > s_config.qc.max_diff_age_s) {
        return false;
    }
    /* Once HP is active (or Control mode), require real hAcc/vAcc — no zero bypass. */
    bool require_acc = ubx_comm_hp_active() || s_config.mode == SURVEY_MODE_CONTROL;
    if (require_acc) {
        if (q->h_acc_m <= 0.0f || q->h_acc_m > s_config.qc.max_h_acc_m) {
            return false;
        }
        if (q->v_acc_m <= 0.0f || q->v_acc_m > s_config.qc.max_v_acc_m) {
            return false;
        }
    } else {
        if (q->h_acc_m > 0.0f && q->h_acc_m > s_config.qc.max_h_acc_m) {
            return false;
        }
        if (q->v_acc_m > 0.0f && q->v_acc_m > s_config.qc.max_v_acc_m) {
            return false;
        }
    }
    if (imu->valid && imu->tilt_deg > s_config.qc.max_tilt_deg) {
        return false;
    }
    return true;
}

static void update_capture_readiness(void)
{
    gnss_quality_t q = getCurrentQuality();
    imu_attitude_t imu = imu_handler_get_attitude();
    if (sample_qc_ok(&q, &imu)) {
        if (s_rtk_ready_since_us == 0) {
            s_rtk_ready_since_us = esp_timer_get_time();
        }
    } else {
        s_rtk_ready_since_us = 0;
    }

    if (s_phase == SURVEY_PHASE_AWAIT_REINIT) {
        if (q.carr_soln != 2) {
            s_reinit_saw_nonfixed = true;
        } else if (s_reinit_saw_nonfixed && capture_readiness_ok()) {
            s_phase = SURVEY_PHASE_OCC2;
            char payload[96];
            snprintf(payload, sizeof(payload), "{\"ok\":true,\"point_id\":\"%s\"}", s_pending_point.point_id);
            ws_server_send_event("reinit_complete", payload);
        }
    }
}

static float rtk_ready_age_s(void)
{
    if (s_rtk_ready_since_us == 0) {
        return 0.0f;
    }
    return (float)(esp_timer_get_time() - s_rtk_ready_since_us) / 1000000.0f;
}

static bool capture_readiness_ok(void)
{
    return s_rtk_ready_since_us > 0 && rtk_ready_age_s() >= (float)s_config.min_rtk_fixed_s;
}

/* WGS-84 metres-per-degree at a given latitude (series expansion, sub-mm accurate). */
static void m_per_deg(double lat_rad, double *m_lat, double *m_lon)
{
    *m_lat = 111132.95 - 559.85 * cos(2.0 * lat_rad) + 1.175 * cos(4.0 * lat_rad);
    *m_lon = 111412.88 * cos(lat_rad) - 93.5 * cos(3.0 * lat_rad);
}

static float horiz_std_m(double mean_lat_deg, double var_lat, double var_lon)
{
    double m_lat, m_lon;
    m_per_deg(mean_lat_deg * M_PI / 180.0, &m_lat, &m_lon);
    return (float)sqrt(fmax(0.0, var_lat) * m_lat * m_lat + fmax(0.0, var_lon) * m_lon * m_lon);
}

static double horiz_dist_m(double lat1, double lon1, double lat2, double lon2)
{
    double m_lat, m_lon;
    m_per_deg(0.5 * (lat1 + lat2) * M_PI / 180.0, &m_lat, &m_lon);
    double dlat_m = (lat2 - lat1) * m_lat;
    double dlon_m = (lon2 - lon1) * m_lon;
    return sqrt(dlat_m * dlat_m + dlon_m * dlon_m);
}

static void compute_comp_variance(double *var_clat, double *var_clon, double *var_ch)
{
    double n = (double)s_capture_samples;
    *var_clat = s_sum_dclat2 / n - (s_sum_dclat / n) * (s_sum_dclat / n);
    *var_clon = s_sum_dclon2 / n - (s_sum_dclon / n) * (s_sum_dclon / n);
    *var_ch = s_sum_dch2 / n - (s_sum_dch / n) * (s_sum_dch / n);
}

static void update_live_std(void)
{
    if (s_capture_samples < 2) {
        s_live_horiz_std = 0.0f;
        s_live_vert_std = 0.0f;
        s_live_comp_horiz_std = 0.0f;
        return;
    }
    double n = (double)s_capture_samples;
    double mean_clat = s_sum_clat / n;
    double var_clat, var_clon, var_ch;
    compute_comp_variance(&var_clat, &var_clon, &var_ch);
    s_live_horiz_std = horiz_std_m(mean_clat, var_clat, var_clon);
    s_live_vert_std = (float)sqrt(fmax(0.0, var_ch));
    s_live_comp_horiz_std = s_live_horiz_std;
}

static bool qc_pass(const gnss_quality_t *q, const imu_attitude_t *imu, float horiz_std, float vert_std, char *msg,
                    size_t msg_len)
{
    if (!q->valid || q->carr_soln != 2) {
        snprintf(msg, msg_len, "RTK not fixed");
        return false;
    }
    if (s_config.mode == SURVEY_MODE_CONTROL && !ubx_comm_hp_active()) {
        snprintf(msg, msg_len, "HPPOSLLH required");
        return false;
    }
    if (q->num_sv < s_config.qc.min_num_sv) {
        snprintf(msg, msg_len, "numSV %u < %u", q->num_sv, s_config.qc.min_num_sv);
        return false;
    }
    if (q->p_dop > s_config.qc.max_p_dop) {
        snprintf(msg, msg_len, "pDOP %.2f > %.2f", q->p_dop, s_config.qc.max_p_dop);
        return false;
    }
    if (q->diff_age_s > s_config.qc.max_diff_age_s) {
        snprintf(msg, msg_len, "diff age %.1fs > %.1fs", q->diff_age_s, s_config.qc.max_diff_age_s);
        return false;
    }
    if (imu->valid && imu->tilt_deg > s_config.qc.max_tilt_deg) {
        snprintf(msg, msg_len, "tilt %.1f > %.1f deg", imu->tilt_deg, s_config.qc.max_tilt_deg);
        return false;
    }
    /* Dual CQ gate: tip sigma AND receiver accuracy must both pass (no zero bypass). */
    if (q->h_acc_m <= 0.0f || q->h_acc_m > s_config.qc.max_h_acc_m) {
        snprintf(msg, msg_len, "hAcc %.3fm > %.3fm", q->h_acc_m, s_config.qc.max_h_acc_m);
        return false;
    }
    if (q->v_acc_m <= 0.0f || q->v_acc_m > s_config.qc.max_v_acc_m) {
        snprintf(msg, msg_len, "vAcc %.3fm > %.3fm", q->v_acc_m, s_config.qc.max_v_acc_m);
        return false;
    }
    if (horiz_std <= 0.0f || horiz_std > s_config.qc.max_horiz_std_m) {
        snprintf(msg, msg_len, "horiz std %.3fm > %.3fm", horiz_std, s_config.qc.max_horiz_std_m);
        return false;
    }
    if (vert_std > s_config.qc.max_h_std_m) {
        snprintf(msg, msg_len, "vert std %.3fm > %.3fm", vert_std, s_config.qc.max_h_std_m);
        return false;
    }
    snprintf(msg, msg_len, "ok");
    return true;
}

gnss_quality_t getCurrentQuality(void)
{
    gnss_quality_t q = ubx_comm_get_quality();
    ntrip_status_t nt = ntrip_client_get_status();
    q.diff_age_s = nt.correction_age_s;
    /* Apply H = h − N so MSL uses manual geoid when GNSS N is missing/wrong. */
    geoid_apply(&q.pos);
    return q;
}

gnss_position_t computeTiltCompensatedPoint(float hi_m)
{
    gnss_quality_t q = getCurrentQuality();
    return imu_handler_compensate(&q.pos, hi_m);
}

static void reset_accumulators(void)
{
    s_capture_samples = 0;
    s_capture_bad_samples = 0;
    s_last_epoch_ms = 0;
    s_sum_lat = s_sum_lon = s_sum_h = s_sum_hell = 0;
    s_sum_clat = s_sum_clon = s_sum_ch = s_sum_chell = 0;
    s_have_ref = false;
    s_ref_clat = s_ref_clon = s_ref_ch = 0;
    s_sum_dclat = s_sum_dclon = s_sum_dch = 0;
    s_sum_dclat2 = s_sum_dclon2 = s_sum_dch2 = 0;
    s_live_horiz_std = 0.0f;
    s_live_vert_std = 0.0f;
    s_live_comp_horiz_std = 0.0f;
    s_prev_tip_valid = false;
    s_att_ema_init = false;
}

static void add_sample(void)
{
    gnss_quality_t q = getCurrentQuality();
    imu_attitude_t imu = imu_handler_get_attitude();

    if (q.timestamp_ms == s_last_epoch_ms) {
        return;
    }
    uint32_t epoch_ms = q.timestamp_ms;

    if (!q.valid || q.carr_soln != 2) {
        if (s_capture_samples > 0) {
            reset_accumulators();
            s_capture_restarts++;
            ESP_LOGW(TAG, "RTK fix lost — statistics restarted (#%lu)", (unsigned long)s_capture_restarts);
        } else {
            s_capture_bad_samples++;
        }
        s_last_epoch_ms = epoch_ms;
        return;
    }
    s_last_epoch_ms = epoch_ms;

    if (!sample_qc_ok(&q, &imu)) {
        s_capture_bad_samples++;
        return;
    }

    /* EMA-filter attitude so 0–1° hold jitter does not inflate tip σ.
     * Instantaneous tilt is still used above for the 5° QC gate. */
    imu_attitude_t filt = imu;
    if (imu.valid) {
        float qw = imu.quat_w;
        float qx = imu.quat_x;
        float qy = imu.quat_y;
        float qz = imu.quat_z;
        if (!s_att_ema_init) {
            s_ema_qw = qw;
            s_ema_qx = qx;
            s_ema_qy = qy;
            s_ema_qz = qz;
            s_att_ema_init = true;
        } else {
            if ((qw * s_ema_qw + qx * s_ema_qx + qy * s_ema_qy + qz * s_ema_qz) < 0.0f) {
                qw = -qw;
                qx = -qx;
                qy = -qy;
                qz = -qz;
            }
            const float a = SURVEY_ATT_EMA_ALPHA;
            const float b = 1.0f - a;
            s_ema_qw = a * qw + b * s_ema_qw;
            s_ema_qx = a * qx + b * s_ema_qx;
            s_ema_qy = a * qy + b * s_ema_qy;
            s_ema_qz = a * qz + b * s_ema_qz;
            float n = sqrtf(s_ema_qw * s_ema_qw + s_ema_qx * s_ema_qx + s_ema_qy * s_ema_qy + s_ema_qz * s_ema_qz);
            if (n > 0.0f) {
                s_ema_qw /= n;
                s_ema_qx /= n;
                s_ema_qy /= n;
                s_ema_qz /= n;
            }
        }
        filt.quat_w = s_ema_qw;
        filt.quat_x = s_ema_qx;
        filt.quat_y = s_ema_qy;
        filt.quat_z = s_ema_qz;
        filt.valid = true;
    }

    gnss_position_t comp = imu_handler_compensate_with_attitude(&q.pos, s_capture_hi, &filt);

    /* Soft-restart if tip moved between epochs — brief wobble must not poison σ. */
    if (s_prev_tip_valid && s_capture_samples > 0) {
        double dh = horiz_dist_m(s_prev_clat, s_prev_clon, comp.lat_deg, comp.lon_deg);
        double dv = fabs(comp.h_msl_m - s_prev_ch);
        if (dh > (double)SURVEY_TIP_MOTION_RESTART_H_M || dv > (double)SURVEY_TIP_MOTION_RESTART_V_M) {
            reset_accumulators();
            s_capture_restarts++;
            s_last_epoch_ms = epoch_ms;
            /* Keep filtered attitude continuity across a soft restart. */
            if (imu.valid) {
                s_ema_qw = filt.quat_w;
                s_ema_qx = filt.quat_x;
                s_ema_qy = filt.quat_y;
                s_ema_qz = filt.quat_z;
                s_att_ema_init = true;
            }
            ESP_LOGW(TAG, "tip motion %.0fmm H / %.0fmm V — statistics restarted (#%lu)", dh * 1000.0, dv * 1000.0,
                     (unsigned long)s_capture_restarts);
        }
    }
    s_prev_clat = comp.lat_deg;
    s_prev_clon = comp.lon_deg;
    s_prev_ch = comp.h_msl_m;
    s_prev_tip_valid = true;

    if (!s_have_ref) {
        s_have_ref = true;
        s_ref_clat = comp.lat_deg;
        s_ref_clon = comp.lon_deg;
        s_ref_ch = comp.h_msl_m;
    }

    s_sum_lat += q.pos.lat_deg;
    s_sum_lon += q.pos.lon_deg;
    s_sum_h += q.pos.h_msl_m;
    s_sum_hell += q.pos.h_ell_m;
    s_sum_clat += comp.lat_deg;
    s_sum_clon += comp.lon_deg;
    s_sum_ch += comp.h_msl_m;
    s_sum_chell += comp.h_ell_m;

    double dclat = comp.lat_deg - s_ref_clat;
    double dclon = comp.lon_deg - s_ref_clon;
    double dch = comp.h_msl_m - s_ref_ch;
    s_sum_dclat += dclat;
    s_sum_dclon += dclon;
    s_sum_dch += dch;
    s_sum_dclat2 += dclat * dclat;
    s_sum_dclon2 += dclon * dclon;
    s_sum_dch2 += dch * dch;

    s_capture_samples++;
    update_live_std();
}

static bool build_mean_point(survey_point_t *pt, char *qc_msg, size_t qc_len)
{
    if (s_capture_samples < SURVEY_MIN_QC_SAMPLES) {
        snprintf(qc_msg, qc_len, "insufficient QC-passing samples");
        return false;
    }

    double n = (double)s_capture_samples;
    double mean_lat = s_sum_lat / n;
    double mean_lon = s_sum_lon / n;
    double mean_h = s_sum_h / n;
    double mean_hell = s_sum_hell / n;
    double mean_clat = s_sum_clat / n;
    double mean_clon = s_sum_clon / n;
    double mean_ch = s_sum_ch / n;
    double mean_chell = s_sum_chell / n;
    double var_clat, var_clon, var_ch;
    compute_comp_variance(&var_clat, &var_clon, &var_ch);
    float horiz_std = horiz_std_m(mean_clat, var_clat, var_clon);
    float vert_std = (float)sqrt(fmax(0.0, var_ch));

    if (s_capture_bad_samples > 0) {
        float bad_pct = 100.0f * (float)s_capture_bad_samples / (float)(s_capture_samples + s_capture_bad_samples);
        if (bad_pct > 10.0f) {
            snprintf(qc_msg, qc_len, "unstable during occupation");
            return false;
        }
    }

    gnss_quality_t q = getCurrentQuality();
    imu_attitude_t imu = imu_handler_get_attitude();
    if (!qc_pass(&q, &imu, horiz_std, vert_std, qc_msg, qc_len)) {
        return false;
    }

    memset(pt, 0, sizeof(*pt));
    strncpy(pt->point_id, s_capture_id, sizeof(pt->point_id) - 1);
    pt->gps_timestamp_ms = (uint64_t)(esp_timer_get_time() / 1000);
    pt->antenna.lat_deg = mean_lat;
    pt->antenna.lon_deg = mean_lon;
    pt->antenna.h_msl_m = mean_h;
    pt->antenna.h_ell_m = mean_hell;
    pt->antenna.valid = true;
    pt->compensated.lat_deg = mean_clat;
    pt->compensated.lon_deg = mean_clon;
    pt->compensated.h_msl_m = mean_ch;
    pt->compensated.h_ell_m = mean_chell;
    pt->compensated.valid = true;
    pt->quality = q;
    pt->imu = imu;
    pt->hi_m = s_capture_hi;
    pt->horiz_std_m = horiz_std;
    pt->vert_std_m = vert_std;
    pt->passed_qc = true;
    pt->mode = s_config.mode;
    strncpy(pt->qc_message, qc_msg, sizeof(pt->qc_message) - 1);
    return true;
}

static void store_final_point(survey_point_t *pt)
{
    if (s_point_count >= DGPS_MAX_SESSION_POINTS) {
        s_state = SURVEY_STATE_REJECTED;
        strncpy(s_last_qc, "session full", sizeof(s_last_qc) - 1);
        ws_server_send_event("capture_rejected", "{\"reason\":\"session full\"}");
        s_state = SURVEY_STATE_IDLE;
        return;
    }

    pt->accepted = true;
    s_points[s_point_count++] = *pt;
    data_logger_record_point(pt);
    persist_points();

    s_state = SURVEY_STATE_RECORDED;
    char payload[512];
    int written = snprintf(payload, sizeof(payload),
                           "{\"point_id\":\"%s\",\"lat\":%.9f,\"lon\":%.9f,\"h_msl\":%.3f,\"h_ell\":%.3f,"
                           "\"comp_lat\":%.9f,\"comp_lon\":%.9f,\"comp_h\":%.3f,\"comp_h_ell\":%.3f,"
                           "\"horiz_std_m\":%.4f,\"vert_std_m\":%.4f,\"mode\":\"%s\",\"occupation_index\":%u,"
                           "\"pair_delta_m\":%.4f,\"pair_delta_v_m\":%.4f,\"accepted\":true}",
                           pt->point_id, pt->antenna.lat_deg, pt->antenna.lon_deg, pt->antenna.h_msl_m,
                           pt->antenna.h_ell_m, pt->compensated.lat_deg, pt->compensated.lon_deg,
                           pt->compensated.h_msl_m, pt->compensated.h_ell_m, pt->horiz_std_m, pt->vert_std_m,
                           pt->mode == SURVEY_MODE_CONTROL ? "control" : "topo", (unsigned)pt->occupation_index,
                           pt->pair_delta_m, pt->pair_delta_v_m);
    (void)written;
    ws_server_send_event("point_recorded", payload);
    s_phase = SURVEY_PHASE_IDLE;
    s_pending_occ1 = false;
    s_live_pair_delta_m = 0.0f;
    s_state = SURVEY_STATE_IDLE;
}

static void finish_capture(bool cancelled)
{
    s_capture_converging = false;
    if (cancelled) {
        s_state = SURVEY_STATE_IDLE;
        strncpy(s_last_qc, "cancelled", sizeof(s_last_qc) - 1);
        ws_server_send_event("capture_cancelled", NULL);
        return;
    }

    s_state = SURVEY_STATE_QC;
    char qc_msg[DGPS_MAX_QC_MSG_LEN];
    survey_point_t pt;
    if (!build_mean_point(&pt, qc_msg, sizeof(qc_msg))) {
        s_state = SURVEY_STATE_REJECTED;
        strncpy(s_last_qc, qc_msg, sizeof(s_last_qc) - 1);
        char payload[128];
        snprintf(payload, sizeof(payload), "{\"reason\":\"%s\"}", qc_msg);
        ws_server_send_event("capture_rejected", payload);
        s_state = SURVEY_STATE_IDLE;
        return;
    }

    if (s_config.mode == SURVEY_MODE_CONTROL && s_config.require_double_occupation) {
        if (!s_pending_occ1) {
            pt.occupation_index = 1;
            pt.accepted = false;
            s_pending_point = pt;
            s_pending_occ1 = true;
            s_phase = SURVEY_PHASE_AWAIT_REINIT;
            s_reinit_saw_nonfixed = false;
            s_state = SURVEY_STATE_IDLE;
            /* Persist pending occ1 so Session/SD survive reboot mid-pair. */
            if (s_point_count < DGPS_MAX_SESSION_POINTS) {
                s_points[s_point_count++] = pt;
                persist_points();
            }
            strncpy(s_last_qc, "occupation1 stored — reinit required", sizeof(s_last_qc) - 1);
            char payload[256];
            snprintf(payload, sizeof(payload),
                     "{\"point_id\":\"%s\",\"comp_lat\":%.9f,\"comp_lon\":%.9f,\"horiz_std_m\":%.4f,\"vert_std_m\":%.4f}",
                     pt.point_id, pt.compensated.lat_deg, pt.compensated.lon_deg, pt.horiz_std_m, pt.vert_std_m);
            ws_server_send_event("occupation1_stored", payload);
            ws_server_send_event("reinit_required", "{\"ok\":true}");
            ESP_LOGI(TAG, "Control occ1 stored for %s — await reinit", pt.point_id);
            return;
        }

        if (strcmp(s_pending_point.point_id, pt.point_id) != 0) {
            s_state = SURVEY_STATE_REJECTED;
            strncpy(s_last_qc, "point_id mismatch for occ2", sizeof(s_last_qc) - 1);
            ws_server_send_event("capture_rejected", "{\"reason\":\"point_id must match occupation 1\"}");
            s_state = SURVEY_STATE_IDLE;
            return;
        }

        double dh = horiz_dist_m(s_pending_point.compensated.lat_deg, s_pending_point.compensated.lon_deg,
                                 pt.compensated.lat_deg, pt.compensated.lon_deg);
        double dv = fabs(pt.compensated.h_msl_m - s_pending_point.compensated.h_msl_m);
        s_live_pair_delta_m = (float)dh;
        pt.occupation_index = 2;
        pt.pair_delta_m = (float)dh;
        pt.pair_delta_v_m = (float)dv;

        if (dh > (double)s_config.max_pair_delta_h_m || dv > (double)s_config.max_pair_delta_v_m) {
            s_pending_occ1 = false;
            s_phase = SURVEY_PHASE_IDLE;
            if (s_point_count > 0) {
                uint32_t last = s_point_count - 1;
                if (!s_points[last].accepted && s_points[last].occupation_index == 1 &&
                    strcmp(s_points[last].point_id, pt.point_id) == 0) {
                    s_point_count--;
                    persist_points();
                }
            }
            s_state = SURVEY_STATE_REJECTED;
            char payload[160];
            snprintf(payload, sizeof(payload),
                     "{\"reason\":\"pair delta %.0fmm H / %.0fmm V exceeds limit\"}", dh * 1000.0, dv * 1000.0);
            strncpy(s_last_qc, "pair delta exceeded", sizeof(s_last_qc) - 1);
            ws_server_send_event("capture_rejected", payload);
            s_state = SURVEY_STATE_IDLE;
            return;
        }

        /* Average the two occupations for the final accepted point. */
        pt.antenna.lat_deg = 0.5 * (s_pending_point.antenna.lat_deg + pt.antenna.lat_deg);
        pt.antenna.lon_deg = 0.5 * (s_pending_point.antenna.lon_deg + pt.antenna.lon_deg);
        pt.antenna.h_msl_m = 0.5 * (s_pending_point.antenna.h_msl_m + pt.antenna.h_msl_m);
        pt.antenna.h_ell_m = 0.5 * (s_pending_point.antenna.h_ell_m + pt.antenna.h_ell_m);
        pt.compensated.lat_deg = 0.5 * (s_pending_point.compensated.lat_deg + pt.compensated.lat_deg);
        pt.compensated.lon_deg = 0.5 * (s_pending_point.compensated.lon_deg + pt.compensated.lon_deg);
        pt.compensated.h_msl_m = 0.5 * (s_pending_point.compensated.h_msl_m + pt.compensated.h_msl_m);
        pt.compensated.h_ell_m = 0.5 * (s_pending_point.compensated.h_ell_m + pt.compensated.h_ell_m);
        pt.horiz_std_m = fmaxf(s_pending_point.horiz_std_m, pt.horiz_std_m);
        pt.vert_std_m = fmaxf(s_pending_point.vert_std_m, pt.vert_std_m);
        /* Drop the pending occ1 row before storing the accepted average. */
        if (s_point_count > 0) {
            uint32_t last = s_point_count - 1;
            if (!s_points[last].accepted && s_points[last].occupation_index == 1 &&
                strcmp(s_points[last].point_id, pt.point_id) == 0) {
                s_point_count--;
            }
        }
        store_final_point(&pt);
        return;
    }

    pt.occupation_index = 0;
    store_final_point(&pt);
}

static esp_err_t start_occupation(const char *point_id, float hi_m)
{
    if (!point_id || s_state == SURVEY_STATE_OCCUPYING) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_config.mode == SURVEY_MODE_CONTROL && !ubx_comm_hp_active()) {
        ws_server_send_event("capture_rejected", "{\"reason\":\"HPPOSLLH required\"}");
        return ESP_ERR_INVALID_STATE;
    }
    if (s_phase == SURVEY_PHASE_AWAIT_REINIT) {
        ws_server_send_event("capture_rejected", "{\"reason\":\"reinit required before occupation 2\"}");
        return ESP_ERR_INVALID_STATE;
    }
    if (s_pending_occ1 && s_phase == SURVEY_PHASE_OCC2 &&
        strcmp(point_id, s_pending_point.point_id) != 0) {
        ws_server_send_event("capture_rejected", "{\"reason\":\"use same point_id for occupation 2\"}");
        return ESP_ERR_INVALID_STATE;
    }

    update_capture_readiness();
    if (!capture_readiness_ok()) {
        char payload[96];
        snprintf(payload, sizeof(payload),
                 "{\"reason\":\"RTK fixed stable %.0fs required (%.1fs so far)\"}",
                 (double)s_config.min_rtk_fixed_s, (double)rtk_ready_age_s());
        ws_server_send_event("capture_rejected", payload);
        return ESP_ERR_INVALID_STATE;
    }

    strncpy(s_capture_id, point_id, sizeof(s_capture_id) - 1);
    s_capture_hi = hi_m > 0 ? hi_m : s_config.hi_m;
    s_config.hi_m = s_capture_hi;
    reset_accumulators();
    s_capture_restarts = 0;
    s_capture_converging = false;
    s_capture_start_us = esp_timer_get_time();
    s_state = SURVEY_STATE_OCCUPYING;
    s_occupation_pct = 0;
    if (s_config.mode == SURVEY_MODE_CONTROL) {
        if (!s_pending_occ1) {
            s_phase = SURVEY_PHASE_OCC1;
        } else {
            s_phase = SURVEY_PHASE_OCC2;
        }
    }
    ESP_LOGI(TAG, "capture started: %s HI=%.2f mode=%s phase=%d", point_id, s_capture_hi,
             s_config.mode == SURVEY_MODE_CONTROL ? "control" : "topo", (int)s_phase);
    return ESP_OK;
}

esp_err_t capturePoint(const char *point_id, float hi_m)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t err = start_occupation(point_id, hi_m);
    xSemaphoreGive(s_mutex);
    return err;
}

static void survey_task(void *arg)
{
    (void)arg;
    while (true) {
        if (s_button_pending) {
            s_button_pending = false;
            survey_logic_on_button_press();
        }
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        update_capture_readiness();
        if (s_state == SURVEY_STATE_OCCUPYING) {
            add_sample();
            int64_t elapsed_us = esp_timer_get_time() - s_capture_start_us;
            int64_t min_us = (int64_t)s_config.occupation_s * 1000000LL;
            int64_t max_us = (int64_t)s_config.max_occupation_s * 1000000LL;
            if (max_us < min_us) {
                max_us = min_us;
            }
            s_occupation_pct = (uint8_t)fmin(100.0f, (elapsed_us * 100.0f) / (float)min_us);

            bool min_done = elapsed_us >= min_us;
            bool hp_ok = (s_config.mode != SURVEY_MODE_CONTROL) || ubx_comm_hp_active();
            bool converged = s_capture_samples >= SURVEY_MIN_QC_SAMPLES && hp_ok && s_live_horiz_std > 0.0f &&
                             s_live_horiz_std <= s_config.qc.max_horiz_std_m &&
                             s_live_vert_std <= s_config.qc.max_h_std_m;
            gnss_quality_t q = getCurrentQuality();
            if (converged) {
                converged = q.h_acc_m > 0.0f && q.h_acc_m <= s_config.qc.max_h_acc_m && q.v_acc_m > 0.0f &&
                            q.v_acc_m <= s_config.qc.max_v_acc_m;
            }
            s_capture_converging = min_done && !converged;

            if (min_done && converged) {
                s_capture_converging = false;
                xSemaphoreGive(s_mutex);
                finish_capture(false);
            } else if (elapsed_us >= max_us) {
                s_capture_converging = false;
                s_state = SURVEY_STATE_REJECTED;
                char payload[128];
                snprintf(payload, sizeof(payload),
                         "{\"reason\":\"did not converge (sigma h %.0f mm after %u s)\"}",
                         (double)(s_live_horiz_std * 1000.0f), (unsigned)s_config.max_occupation_s);
                strncpy(s_last_qc, "did not converge", sizeof(s_last_qc) - 1);
                s_state = SURVEY_STATE_IDLE;
                xSemaphoreGive(s_mutex);
                ws_server_send_event("capture_rejected", payload);
            } else {
                xSemaphoreGive(s_mutex);
            }
        } else {
            xSemaphoreGive(s_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

static void IRAM_ATTR button_isr(void *arg)
{
    (void)arg;
    s_button_pending = true;
}

void survey_logic_on_button_press(void)
{
    if (s_state == SURVEY_STATE_IDLE && s_phase != SURVEY_PHASE_AWAIT_REINIT) {
        char id[16];
        if (s_pending_occ1) {
            strncpy(id, s_pending_point.point_id, sizeof(id) - 1);
        } else {
            snprintf(id, sizeof(id), "B%03lu", (unsigned long)(s_point_count + 1));
        }
        capturePoint(id, s_config.hi_m);
    }
}

static void send_points_list(void)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "points");
    for (uint32_t i = 0; i < s_point_count; i++) {
        cJSON *p = cJSON_CreateObject();
        cJSON_AddStringToObject(p, "point_id", s_points[i].point_id);
        cJSON_AddNumberToObject(p, "lat", s_points[i].antenna.lat_deg);
        cJSON_AddNumberToObject(p, "lon", s_points[i].antenna.lon_deg);
        cJSON_AddNumberToObject(p, "h_msl", s_points[i].antenna.h_msl_m);
        cJSON_AddNumberToObject(p, "h_ell", s_points[i].antenna.h_ell_m);
        cJSON_AddNumberToObject(p, "comp_lat", s_points[i].compensated.lat_deg);
        cJSON_AddNumberToObject(p, "comp_lon", s_points[i].compensated.lon_deg);
        cJSON_AddNumberToObject(p, "comp_h", s_points[i].compensated.h_msl_m);
        cJSON_AddNumberToObject(p, "comp_h_ell", s_points[i].compensated.h_ell_m);
        cJSON_AddNumberToObject(p, "horiz_std_m", s_points[i].horiz_std_m);
        cJSON_AddNumberToObject(p, "vert_std_m", s_points[i].vert_std_m);
        cJSON_AddStringToObject(p, "mode", s_points[i].mode == SURVEY_MODE_CONTROL ? "control" : "topo");
        cJSON_AddNumberToObject(p, "occupation_index", s_points[i].occupation_index);
        cJSON_AddNumberToObject(p, "pair_delta_m", s_points[i].pair_delta_m);
        cJSON_AddBoolToObject(p, "accepted", s_points[i].accepted);
        cJSON_AddItemToArray(arr, p);
    }
    char *text = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (text) {
        ws_server_send_event("points_list", text);
        free(text);
    }
}

void survey_logic_handle_command(const char *json)
{
    if (!json) {
        return;
    }
    cJSON *root = cJSON_Parse(json);
    if (!root) {
        return;
    }
    cJSON *cmd = cJSON_GetObjectItem(root, "cmd");
    if (!cJSON_IsString(cmd)) {
        cJSON_Delete(root);
        return;
    }

    if (strcmp(cmd->valuestring, "capture") == 0) {
        cJSON *pid = cJSON_GetObjectItem(root, "point_id");
        cJSON *hi = cJSON_GetObjectItem(root, "hi_m");
        const char *id = cJSON_IsString(pid) ? pid->valuestring : "P001";
        float hi_m = cJSON_IsNumber(hi) ? (float)hi->valuedouble : s_config.hi_m;
        capturePoint(id, hi_m);
    } else if (strcmp(cmd->valuestring, "cancel_capture") == 0) {
        if (s_state == SURVEY_STATE_OCCUPYING) {
            finish_capture(true);
        }
    } else if (strcmp(cmd->valuestring, "get_points") == 0) {
        send_points_list();
    } else if (strcmp(cmd->valuestring, "export_session") == 0) {
        data_logger_export_session();
        ws_server_send_event("export_done", NULL);
    } else if (strcmp(cmd->valuestring, "set_config") == 0) {
        cJSON *mode = cJSON_GetObjectItem(root, "mode");
        if (cJSON_IsString(mode)) {
            if (strcmp(mode->valuestring, "topo") == 0) {
                apply_survey_mode(SURVEY_MODE_TOPO);
            } else if (strcmp(mode->valuestring, "control") == 0) {
                apply_survey_mode(SURVEY_MODE_CONTROL);
            }
        }
        cJSON *occ = cJSON_GetObjectItem(root, "occupation_s");
        if (cJSON_IsNumber(occ)) {
            s_config.occupation_s = (uint16_t)occ->valuedouble;
        }
        cJSON *max_occ = cJSON_GetObjectItem(root, "max_occupation_s");
        if (cJSON_IsNumber(max_occ)) {
            s_config.max_occupation_s = (uint16_t)max_occ->valuedouble;
        }
        cJSON *rtk_dwell = cJSON_GetObjectItem(root, "min_rtk_fixed_s");
        if (cJSON_IsNumber(rtk_dwell)) {
            s_config.min_rtk_fixed_s = (uint8_t)rtk_dwell->valuedouble;
        }
        cJSON *qc = cJSON_GetObjectItem(root, "qc");
        if (qc) {
            cJSON *v;
            if ((v = cJSON_GetObjectItem(qc, "min_num_sv")) && cJSON_IsNumber(v)) {
                s_config.qc.min_num_sv = (uint8_t)v->valuedouble;
            }
            if ((v = cJSON_GetObjectItem(qc, "max_p_dop")) && cJSON_IsNumber(v)) {
                s_config.qc.max_p_dop = (float)v->valuedouble;
            }
            if ((v = cJSON_GetObjectItem(qc, "max_diff_age_s")) && cJSON_IsNumber(v)) {
                s_config.qc.max_diff_age_s = (float)v->valuedouble;
            }
            if ((v = cJSON_GetObjectItem(qc, "max_tilt_deg")) && cJSON_IsNumber(v)) {
                s_config.qc.max_tilt_deg = (float)v->valuedouble;
            }
            if ((v = cJSON_GetObjectItem(qc, "max_h_acc_m")) && cJSON_IsNumber(v)) {
                s_config.qc.max_h_acc_m = (float)v->valuedouble;
            }
            if ((v = cJSON_GetObjectItem(qc, "max_v_acc_m")) && cJSON_IsNumber(v)) {
                s_config.qc.max_v_acc_m = (float)v->valuedouble;
            }
            if ((v = cJSON_GetObjectItem(qc, "max_horiz_std_m")) && cJSON_IsNumber(v)) {
                s_config.qc.max_horiz_std_m = (float)v->valuedouble;
            }
            if ((v = cJSON_GetObjectItem(qc, "max_vert_std_m")) && cJSON_IsNumber(v)) {
                s_config.qc.max_h_std_m = (float)v->valuedouble;
            }
        }
        cJSON *hi_cfg = cJSON_GetObjectItem(root, "hi_m");
        if (cJSON_IsNumber(hi_cfg)) {
            s_config.hi_m = (float)hi_cfg->valuedouble;
        }
    } else if (strcmp(cmd->valuestring, "set_geoid") == 0) {
        cJSON *manual = cJSON_GetObjectItem(root, "manual");
        cJSON *n = cJSON_GetObjectItem(root, "n_m");
        bool en = cJSON_IsTrue(manual) || (cJSON_IsNumber(manual) && manual->valuedouble != 0);
        double n_m = cJSON_IsNumber(n) ? n->valuedouble : geoid_get_status().n_applied_m;
        if (geoid_set_manual(en, n_m) == ESP_OK) {
            geoid_status_t st = geoid_get_status();
            char payload[160];
            snprintf(payload, sizeof(payload),
                     "{\"ok\":true,\"manual\":%s,\"n_m\":%.4f,\"source\":\"%s\"}", en ? "true" : "false",
                     en ? n_m : st.n_gnss_m, en ? "manual" : "gnss");
            ws_server_send_event("geoid_updated", payload);
        } else {
            ws_server_send_event("geoid_updated", "{\"ok\":false}");
        }
    } else if (strcmp(cmd->valuestring, "calibrate_geoid") == 0) {
        cJSON *known = cJSON_GetObjectItem(root, "known_h_msl_m");
        if (cJSON_IsNumber(known)) {
            /* Known H refers to the ground point under the pole tip, so
             * calibrate against the tilt/HI-compensated tip height. */
            gnss_position_t tip = computeTiltCompensatedPoint(s_config.hi_m);
            if (tip.valid &&
                geoid_calibrate_from_known_msl(tip.h_ell_m, known->valuedouble) == ESP_OK) {
                geoid_status_t st = geoid_get_status();
                char payload[192];
                snprintf(payload, sizeof(payload),
                         "{\"ok\":true,\"manual\":true,\"n_m\":%.4f,\"h_ell\":%.4f,\"known_h_msl\":%.4f,\"H\":%.4f}",
                         st.n_applied_m, tip.h_ell_m, known->valuedouble,
                         tip.h_ell_m - st.n_applied_m);
                ws_server_send_event("geoid_updated", payload);
            } else {
                ws_server_send_event("geoid_updated", "{\"ok\":false,\"reason\":\"no GNSS fix\"}");
            }
        }
    }
    cJSON_Delete(root);
}

rover_snapshot_t survey_logic_get_snapshot(void)
{
    rover_snapshot_t snap = {0};
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    snap.gnss = getCurrentQuality();
    snap.imu = imu_handler_get_attitude();
    snap.imu_cal = imu_handler_get_calibration();
    snap.ubx_msg_count = ubx_comm_get_msg_stats(snap.ubx_msgs, DGPS_MAX_UBX_MSG_STATS);
    snap.ntrip = ntrip_client_get_status();
    snap.survey_state = s_state;
    snap.occupation_pct = s_occupation_pct;
    strncpy(snap.last_qc, s_last_qc, sizeof(snap.last_qc) - 1);
    snap.session_point_count = s_point_count;
    snap.capture_samples = s_capture_samples;
    snap.capture_bad_samples = s_capture_bad_samples;
    snap.capture_horiz_std_m = s_live_horiz_std;
    snap.capture_vert_std_m = s_live_vert_std;
    snap.capture_comp_horiz_std_m = s_live_comp_horiz_std;
    snap.capture_live_ok = sample_qc_ok(&snap.gnss, &snap.imu) && s_live_horiz_std > 0.0f &&
                           s_live_horiz_std <= s_config.qc.max_horiz_std_m &&
                           s_live_vert_std <= s_config.qc.max_h_std_m && s_capture_samples >= 2;
    snap.rtk_ready_age_s = rtk_ready_age_s();
    snap.min_rtk_fixed_s = s_config.min_rtk_fixed_s;
    snap.capture_ready = capture_readiness_ok() && s_phase != SURVEY_PHASE_AWAIT_REINIT &&
                         (s_config.mode != SURVEY_MODE_CONTROL || ubx_comm_hp_active());
    snap.hp_active = ubx_comm_hp_active();
    snap.capture_converging = s_capture_converging;
    snap.capture_restarts = s_capture_restarts;
    snap.max_occupation_s = s_config.max_occupation_s;
    snap.mode = s_config.mode;
    snap.phase = s_phase;
    if (s_pending_occ1) {
        strncpy(snap.pending_point_id, s_pending_point.point_id, sizeof(snap.pending_point_id) - 1);
    }
    snap.pair_delta_m = s_live_pair_delta_m;
    snap.compensated = computeTiltCompensatedPoint(s_config.hi_m);
    xSemaphoreGive(s_mutex);
    return snap;
}

esp_err_t survey_logic_init(void)
{
    s_mutex = xSemaphoreCreateMutex();
    s_config.hi_m = 1.55f;
    survey_mode_t mode = SURVEY_MODE_CONTROL;
    nvs_load_survey_meta(&mode);
    apply_survey_mode(mode);

    s_point_count = data_logger_load_session_points(s_points, DGPS_MAX_SESSION_POINTS);
    /* Restore Control mid-pair state if last point is pending occ1. */
    if (s_point_count > 0) {
        const survey_point_t *last = &s_points[s_point_count - 1];
        if (!last->accepted && last->occupation_index == 1 && last->mode == SURVEY_MODE_CONTROL) {
            s_pending_point = *last;
            s_pending_occ1 = true;
            s_phase = SURVEY_PHASE_AWAIT_REINIT;
            s_reinit_saw_nonfixed = false;
            ESP_LOGI(TAG, "restored pending Control occ1 for %s", last->point_id);
        }
    }

    gpio_config_t btn = {
        .pin_bit_mask = 1ULL << CAPTURE_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = CAPTURE_BUTTON_ACTIVE_LOW ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&btn);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(CAPTURE_BUTTON_GPIO, button_isr, NULL);

    ESP_LOGI(TAG, "survey logic initialized (mode=%s, reloaded=%lu points)",
             s_config.mode == SURVEY_MODE_CONTROL ? "control" : "topo", (unsigned long)s_point_count);
    return ESP_OK;
}

void survey_logic_start_task(void)
{
    /* 16 KB: finish_capture runs fprintf(%f), cJSON persist, SD write and the
     * WebSocket TCP send all on this stack — 8 KB overflowed at capture end. */
    xTaskCreatePinnedToCore(survey_task, "survey", 16384, NULL, 6, NULL, 1);
}

uint32_t survey_logic_get_point_count(void)
{
    return s_point_count;
}

const survey_point_t *survey_logic_get_points(void)
{
    return s_points;
}
