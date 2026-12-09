#pragma once

#include <stdint.h>

#include "esp_err.h"

typedef enum {
    STATUS_LED_OFF = 0,
    STATUS_LED_INIT,      /* amber — boot / init in progress */
    STATUS_LED_READY,     /* green — system ready */
    STATUS_LED_ERROR,     /* red — fatal / halt */
    STATUS_LED_WIFI,      /* blue — WiFi / network step */
} status_led_color_t;

esp_err_t status_led_init(void);
void status_led_set_color(status_led_color_t color);
void status_led_set_rgb(uint8_t r, uint8_t g, uint8_t b);
void status_led_blink(status_led_color_t color, int on_ms, int off_ms, int cycles);
void status_led_off(void);
