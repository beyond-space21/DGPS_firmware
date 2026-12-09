#pragma once

/* ZED-F9P UART — module TX -> ESP RX, module RX -> ESP TX */
#define GNSS_UART_NUM UART_NUM_1
#define GNSS_UART_TX_PIN 18
#define GNSS_UART_RX_PIN 17
#define GNSS_UART_BAUD 115200
#define GNSS_UART_BUF_SIZE 2048
#define GNSS_UART_SWAP_TX_RX 0
#define GNSS_BOOT_DELAY_MS 500

/* BNO055 I2C */
#define IMU_I2C_PORT I2C_NUM_0
#define IMU_I2C_SDA_PIN 8
#define IMU_I2C_SCL_PIN 9
#define IMU_I2C_FREQ_HZ 400000
#define IMU_BNO055_ADDR 0x28
#define IMU_UPDATE_PERIOD_MS 10
#define IMU_READ_ERROR_RETRY_MS 50
#define IMU_MAG_CAL_TIMEOUT_MS 60000
#define IMU_MAG_CAL_MIN_STATUS 3
#define IMU_UPRIGHT_SAMPLE_COUNT 10
#define IMU_CAL_SAVE_INTERVAL_MS 30000

/* Lever arms in body frame (metres): antenna ARP -> IMU, IMU -> pole tip.
 * Note: the vertical antenna->tip distance comes from the operator-entered
 * HI (full ARP->tip length), so the Z values here are informational only
 * and are NOT added during tilt compensation. Only X/Y offsets apply. */
#define LEVER_ARM_ANT_TO_IMU_X 0.0f
#define LEVER_ARM_ANT_TO_IMU_Y 0.0f
#define LEVER_ARM_ANT_TO_IMU_Z 0.335f
#define LEVER_ARM_IMU_TO_TIP_X 0.0f
#define LEVER_ARM_IMU_TO_TIP_Y 0.0f
#define LEVER_ARM_IMU_TO_TIP_Z 0.93f

/* SD card — SDMMC 1-line (adjust to your wiring) */
#define SDMMC_CLK_PIN 39
#define SDMMC_CMD_PIN 38
#define SDMMC_D0_PIN 40
#define SDMMC_MOUNT_POINT "/sdcard"

/* Optional capture button (active low, internal pull-up) */
#define CAPTURE_BUTTON_GPIO 0
#define CAPTURE_BUTTON_ACTIVE_LOW 1

/* Built-in WS2812 RGB LED on ESP32-S3-DevKitC-1 (GPIO 48) */
#define STATUS_RGB_GPIO 48
#define STATUS_RGB_BRIGHTNESS 32

/* Survey QC — shared */
#define SURVEY_MIN_QC_SAMPLES 10
#define SURVEY_DEFAULT_DIFF_AGE_S 5.0f
/* Soft-restart tip statistics if inter-epoch tip motion exceeds these (metres).
 * Prevents a brief wobble from permanently inflating occupation σ.
 * Thresholds sit above filtered 0–1° hold jitter (~10–15 mm on a ~2 m pole). */
#define SURVEY_TIP_MOTION_RESTART_H_M 0.018f
#define SURVEY_TIP_MOTION_RESTART_V_M 0.030f
/* Attitude EMA during occupation: damps ~0–1° hold noise without hiding real lean.
 * alpha ≈ 1 - exp(-dt/tau); dt≈0.2 s, tau≈0.8 s → ~0.22 */
#define SURVEY_ATT_EMA_ALPHA 0.22f

/* Topo preset (detail / topographic) */
#define SURVEY_TOPO_MIN_OCC_S 30
#define SURVEY_TOPO_MAX_OCC_S 120
#define SURVEY_TOPO_MIN_RTK_S 5
#define SURVEY_TOPO_MAX_H_ACC_M 0.020f
#define SURVEY_TOPO_MAX_V_ACC_M 0.030f
#define SURVEY_TOPO_MAX_HORIZ_STD_M 0.015f
#define SURVEY_TOPO_MAX_VERT_STD_M 0.025f
#define SURVEY_TOPO_MAX_PDOP 2.5f

/* Control preset (1 cm class) — default mode */
#define SURVEY_CTRL_MIN_OCC_S 90
#define SURVEY_CTRL_MAX_OCC_S 180
#define SURVEY_CTRL_MIN_RTK_S 10
#define SURVEY_CTRL_MAX_H_ACC_M 0.010f
#define SURVEY_CTRL_MAX_V_ACC_M 0.020f
#define SURVEY_CTRL_MAX_HORIZ_STD_M 0.010f
#define SURVEY_CTRL_MAX_VERT_STD_M 0.020f
#define SURVEY_CTRL_MAX_PDOP 2.0f
#define SURVEY_CTRL_MAX_PAIR_DH_M 0.020f
#define SURVEY_CTRL_MAX_PAIR_DV_M 0.050f

/* Legacy aliases used by older code paths */
#define SURVEY_MIN_RTK_FIXED_S SURVEY_CTRL_MIN_RTK_S
#define SURVEY_MAX_OCCUPATION_S SURVEY_CTRL_MAX_OCC_S
#define SURVEY_MAX_H_ACC_M SURVEY_CTRL_MAX_H_ACC_M
#define SURVEY_MAX_V_ACC_M SURVEY_CTRL_MAX_V_ACC_M
#define SURVEY_MAX_HORIZ_STD_M SURVEY_CTRL_MAX_HORIZ_STD_M
#define SURVEY_MAX_VERT_STD_M SURVEY_CTRL_MAX_VERT_STD_M

/* WebSocket server */
#define WS_SERVER_PORT 8080
#define WS_TELEMETRY_PERIOD_MS 50

/* mDNS hostname (ws://dgps-rover.local:8080/ws) */
#define MDNS_HOSTNAME "dgps-rover"
