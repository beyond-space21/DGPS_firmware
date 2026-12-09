#include "geoid.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_store.h"

static const char *TAG = "geoid";

/* If |N| from the receiver is below this, treat the module geoid as missing/useless. */
#ifndef GEOID_GNSS_WEAK_M
#define GEOID_GNSS_WEAK_M 5.0
#endif

#define NVS_NS "dgps_geoid"
#define NVS_KEY_EN "manual_en"
#define NVS_KEY_N "manual_n"

static bool s_manual_en;
static double s_manual_n_m;
static geoid_status_t s_last;

static esp_err_t persist(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(h, NVS_KEY_EN, s_manual_en ? 1 : 0);
    if (err == ESP_OK) {
        int32_t n_mm = (int32_t)lround(s_manual_n_m * 1000.0);
        err = nvs_set_i32(h, NVS_KEY_N, n_mm);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

esp_err_t geoid_init(void)
{
    memset(&s_last, 0, sizeof(s_last));
    s_manual_en = false;
    s_manual_n_m = 0.0;

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "no saved geoid override (using GNSS N)");
        return ESP_OK;
    }
    uint8_t en = 0;
    int32_t n_mm = 0;
    if (nvs_get_u8(h, NVS_KEY_EN, &en) == ESP_OK) {
        s_manual_en = en != 0;
    }
    if (nvs_get_i32(h, NVS_KEY_N, &n_mm) == ESP_OK) {
        s_manual_n_m = n_mm / 1000.0;
    }
    nvs_close(h);
    ESP_LOGI(TAG, "geoid init manual=%d N=%.3f m", (int)s_manual_en, s_manual_n_m);
    return ESP_OK;
}

esp_err_t geoid_set_manual(bool enable, double n_m)
{
    s_manual_en = enable;
    if (enable) {
        s_manual_n_m = n_m;
        s_last.source = GEOID_SRC_MANUAL;
        s_last.n_applied_m = s_manual_n_m;
    } else {
        s_last.source = GEOID_SRC_GNSS;
        s_last.n_applied_m = s_last.n_gnss_m;
    }
    s_last.manual_enabled = s_manual_en;
    ESP_LOGI(TAG, "geoid manual %s N=%.3f m", enable ? "ON" : "OFF", s_manual_n_m);
    return persist();
}

esp_err_t geoid_calibrate_from_known_msl(double h_ell_m, double known_h_msl_m)
{
    /* H = h − N  ⇒  N = h − H */
    double n = h_ell_m - known_h_msl_m;
    ESP_LOGI(TAG, "geoid calibrate: h=%.3f H_known=%.3f → N=%.3f m", h_ell_m, known_h_msl_m, n);
    return geoid_set_manual(true, n);
}

geoid_status_t geoid_get_status(void)
{
    return s_last;
}

geoid_status_t geoid_apply(gnss_position_t *pos)
{
    geoid_status_t st = {0};
    st.manual_enabled = s_manual_en;
    if (!pos || !pos->valid) {
        s_last = st;
        return st;
    }

    st.n_gnss_m = pos->h_ell_m - pos->h_msl_m;
    st.gnss_geoid_weak = fabs(st.n_gnss_m) < GEOID_GNSS_WEAK_M;

    if (s_manual_en) {
        st.source = GEOID_SRC_MANUAL;
        st.n_applied_m = s_manual_n_m;
    } else {
        st.source = GEOID_SRC_GNSS;
        st.n_applied_m = st.n_gnss_m;
    }

    /* Orthometric / MSL height from ellipsoidal RTK height. */
    pos->h_msl_m = pos->h_ell_m - st.n_applied_m;
    s_last = st;
    return st;
}
