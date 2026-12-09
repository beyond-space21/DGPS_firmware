#include "nvs_store.h"

#include "esp_log.h"
#include "nvs_flash.h"

static const char *TAG = "nvs";
static bool s_inited;

esp_err_t dgps_nvs_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "erasing NVS partition");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err == ESP_OK) {
        s_inited = true;
    }
    return err;
}
