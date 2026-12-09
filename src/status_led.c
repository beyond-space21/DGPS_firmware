#include "status_led.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hardware_config.h"
#include "led_strip.h"

static const char *TAG = "rgb_led";

static led_strip_handle_t s_strip;
static bool s_ready;

static void scale_rgb(uint8_t r, uint8_t g, uint8_t b, uint8_t *out_r, uint8_t *out_g, uint8_t *out_b)
{
    *out_r = (uint8_t)((r * STATUS_RGB_BRIGHTNESS) / 255);
    *out_g = (uint8_t)((g * STATUS_RGB_BRIGHTNESS) / 255);
    *out_b = (uint8_t)((b * STATUS_RGB_BRIGHTNESS) / 255);
}

static void color_to_rgb(status_led_color_t color, uint8_t *r, uint8_t *g, uint8_t *b)
{
    switch (color) {
    case STATUS_LED_INIT:
        *r = 255;
        *g = 120;
        *b = 0;
        break;
    case STATUS_LED_READY:
        *r = 0;
        *g = 255;
        *b = 0;
        break;
    case STATUS_LED_ERROR:
        *r = 255;
        *g = 0;
        *b = 0;
        break;
    case STATUS_LED_WIFI:
        *r = 0;
        *g = 80;
        *b = 255;
        break;
    case STATUS_LED_OFF:
    default:
        *r = 0;
        *g = 0;
        *b = 0;
        break;
    }
}

esp_err_t status_led_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    led_strip_config_t strip_config = {
        .strip_gpio_num = STATUS_RGB_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags = {
            .invert_out = false,
        },
    };

    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .flags = {
            .with_dma = false,
        },
    };

    esp_err_t err = led_strip_new_rmt_device(&strip_config, &rmt_config, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "led_strip init failed: %s", esp_err_to_name(err));
        return err;
    }

    led_strip_clear(s_strip);
    s_ready = true;
    ESP_LOGI(TAG, "onboard RGB LED ready on GPIO %d", STATUS_RGB_GPIO);
    return ESP_OK;
}

void status_led_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_ready || !s_strip) {
        return;
    }
    uint8_t sr, sg, sb;
    scale_rgb(r, g, b, &sr, &sg, &sb);
    led_strip_set_pixel(s_strip, 0, sr, sg, sb);
    led_strip_refresh(s_strip);
}

void status_led_set_color(status_led_color_t color)
{
    uint8_t r, g, b;
    color_to_rgb(color, &r, &g, &b);
    status_led_set_rgb(r, g, b);
}

void status_led_off(void)
{
    status_led_set_color(STATUS_LED_OFF);
}

void status_led_blink(status_led_color_t color, int on_ms, int off_ms, int cycles)
{
    for (int i = 0; i < cycles; i++) {
        status_led_set_color(color);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        status_led_off();
        vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
}
