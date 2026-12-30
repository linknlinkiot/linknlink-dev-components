#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_err.h>
#include <sdkconfig.h>

#include "emotion_storage.h"

/**
 * Compile-time switch for SPI 0x0A08 point-cloud reception.
 * Defaults to Kconfig CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD (disabled by default)
 * and may also be overridden to 1 via compiler -D or before including this header.
 */
#ifndef EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD
#ifdef CONFIG_EMOTION_RADAR_SPI_POINT_CLOUD
#define EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD 1
#else
#define EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD 0
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define EMOTION_RADAR_MAX_TARGETS 8

typedef struct {
    bool occupied;
    uint8_t target_count;
    bool area_occupied[4];
    uint8_t area_target_count[4];
    // Coordinates of the targets that survived the same working-volume
    // filter used by the original radar implementation.  The arrays are
    // fixed-size for up to EMOTION_RADAR_MAX_TARGETS (8) targets per frame.
    float target_x[EMOTION_RADAR_MAX_TARGETS];
    float target_y[EMOTION_RADAR_MAX_TARGETS];
    float target_z[EMOTION_RADAR_MAX_TARGETS];
} emotion_radar_state_t;

/** Version reported by the Andar radar (project, major, minor, patch). */
typedef struct {
    uint8_t project;
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
    bool valid;
} emotion_radar_version_t;

esp_err_t emotion_radar_start(void);
/** Start radar UART. Product mode skips the embedded firmware upgrade. */
esp_err_t emotion_radar_start_ex(bool skip_upgrade);
esp_err_t emotion_radar_get_state(emotion_radar_state_t *state);
esp_err_t emotion_radar_get_config(emotion_radar_config_t *config);
esp_err_t emotion_radar_apply_config(const emotion_radar_config_t *config);
esp_err_t emotion_radar_reset_presence(void);
bool emotion_radar_is_present(void);

/**
 * Factory/product radar check used by AT#RADARCHECK.
 * Retries the version query until timeout_ms. After a valid version, watches
 * raw 0x0A0A presence for 15 seconds and passes when any area is nonzero.
 * On failure, writes a short reason into reason/reason_len when provided.
 */
bool emotion_radar_product_check(uint32_t timeout_ms, char *reason, size_t reason_len);

/** Return the last valid radar version received from the radar. */
esp_err_t emotion_radar_get_version(emotion_radar_version_t *version);

/** Send the Andar 0xFFFF version request and wait for its response. */
esp_err_t emotion_radar_request_version(uint32_t timeout_ms);

/** True while the radar UART is exclusively owned by an upgrade operation. */
bool emotion_radar_upgrade_in_progress(void);

/**
 * Send a firmware image using XMODEM/CRC16.
 *
 * If the radar application is running, the expected version is queried first
 * and the 0x3000 bootloader command is sent when it differs — including across
 * Andar project numbers. If the radar is already requesting XMODEM ('C'), the
 * image is sent without that command. The version is checked again after the
 * radar reboots. The caller owns the image buffer for the duration of this
 * synchronous call.
 */
esp_err_t emotion_radar_upgrade_firmware(const uint8_t *firmware, size_t firmware_size,
                                         const emotion_radar_version_t *expected_version);

/** Upgrade with the image selected by Kconfig, when embedded firmware is enabled. */
esp_err_t emotion_radar_upgrade_embedded_firmware(void);

/** Single 3D point reported by the Andar 0x0A08 point-cloud frame. */
typedef struct __attribute__((packed)) {
    float x;
    float y;
    float z;
    int32_t dop_idx;
    int32_t cluster_id;
} emotion_radar_point_t;

/**
 * Callback invoked for each validated 0x0A08 point-cloud frame received over SPI.
 * The points array is valid only for the duration of this callback.
 */
typedef void (*emotion_radar_point_cloud_cb_t)(const emotion_radar_point_t *points,
                                               size_t point_count,
                                               uint16_t frame_id,
                                               void *user_ctx);

/**
 * Register a consumer callback for SPI 0x0A08 point-cloud frames.
 * Pass cb = NULL to unregister. Returns ESP_ERR_NOT_SUPPORTED when
 * EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD is 0.
 */
esp_err_t emotion_radar_register_point_cloud_callback(emotion_radar_point_cloud_cb_t cb,
                                                      void *user_ctx);

#define EMOTION_RADAR_MAX_POINTS 128
#define EMOTION_RADAR_RANGE_FFT_BINS 64

typedef struct {
    float x;
    float y;
    float z;
    int32_t cluster_id;
    float velocity;
} emotion_radar_cloud_point_t;

typedef struct {
    float x;
    float y;
    float z;
    int32_t track_id;
    float velocity;
} emotion_radar_raw_target_t;

typedef struct {
    uint32_t seq;
    int64_t timestamp_ms;
    uint16_t point_count;
    uint8_t raw_target_count;
    uint8_t fft_bin_count;
    emotion_radar_raw_target_t raw_targets[EMOTION_RADAR_MAX_TARGETS];
    emotion_radar_cloud_point_t points[EMOTION_RADAR_MAX_POINTS];
    float fft_mag_db[EMOTION_RADAR_RANGE_FFT_BINS];
} emotion_radar_live_frame_t;

typedef void (*emotion_radar_frame_cb_t)(void *user_ctx);

/**
 * Callback invoked for each validated Andar TinyFrame received over UART.
 * The payload pointer is valid only for the duration of this callback.
 */
typedef void (*emotion_radar_raw_frame_cb_t)(uint16_t type,
                                             const uint8_t *payload,
                                             size_t payload_size,
                                             void *user_ctx);

esp_err_t emotion_radar_get_live_frame(emotion_radar_live_frame_t *out);
esp_err_t emotion_radar_register_frame_callback(emotion_radar_frame_cb_t cb, void *user_ctx);
esp_err_t emotion_radar_register_raw_frame_callback(emotion_radar_raw_frame_cb_t cb, void *user_ctx);

typedef struct {
    bool enabled;
    bool invert_x;              /**< false: -X -> +X is Enter; true: +X -> -X is Enter */
    float door_x_center_m;      /**< Doorway threshold center X in meters (default 0.0) */
    float hysteresis_half_m;    /**< Hysteresis half-width L in meters (default 0.30) */
    float door_y_min_m;         /**< Doorway Y gate lower bound (default -3.0) */
    float door_y_max_m;         /**< Doorway Y gate upper bound (default 6.0) */
    float door_z_min_m;         /**< Doorway Z gate lower bound (default -3.0) */
    float door_z_max_m;         /**< Doorway Z gate upper bound (default 6.0) */
    float fft_gate_db;          /**< 0x0E02 over-baseline threshold in dB (0 disables; default 5.0) */
} emotion_radar_counter_config_t;

typedef struct {
    uint32_t enter_count;
    uint32_t exit_count;
    int32_t net_count;
    uint32_t seq;
    bool fft_gate_active;
    float fft_peak_gain_db;
} emotion_radar_counter_state_t;

#define EMOTION_RADAR_COUNTER_ROI_ROWS 10
#define EMOTION_RADAR_COUNTER_ROI_COLS 10

typedef struct {
    bool enabled;
    uint16_t rows[EMOTION_RADAR_COUNTER_ROI_ROWS]; /**< bit c (0..9) = Z col [-3..+3], row r (0..9) = X [-3..+3] */
    float x_min_m;
    float x_max_m;
    float z_min_m;
    float z_max_m;
} emotion_radar_counter_roi_t;

esp_err_t emotion_radar_counter_get_config(emotion_radar_counter_config_t *config);
esp_err_t emotion_radar_counter_set_config(const emotion_radar_counter_config_t *config);
esp_err_t emotion_radar_counter_get_roi(emotion_radar_counter_roi_t *roi);
esp_err_t emotion_radar_counter_set_roi(const emotion_radar_counter_roi_t *roi);
esp_err_t emotion_radar_counter_get_state(emotion_radar_counter_state_t *state);
esp_err_t emotion_radar_counter_reset(void);
void emotion_radar_counter_tick(void);
esp_err_t emotion_radar_counter_flush_nvs(void);

#ifdef __cplusplus
}
#endif
