#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_err.h>
#include <sdkconfig.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EMOTION_VSM_MAX_TARGETS 4

#ifdef CONFIG_EMOTION_VSM_PHASE_HISTORY_LEN
#define EMOTION_VSM_PHASE_HISTORY_LEN CONFIG_EMOTION_VSM_PHASE_HISTORY_LEN
#else
#define EMOTION_VSM_PHASE_HISTORY_LEN 64
#endif

/** Single VSM phase waveform sample from Andar frame 0x0A13. */
typedef struct {
    uint32_t seq;
    uint32_t timestamp_ms;
    float total_phase;
    float breath_phase;
    float heart_phase;
} emotion_vsm_phase_t;

/** Latest VSM vital-signs snapshot. */
typedef struct {
    bool valid;
    uint8_t breath_rate_count;
    float breath_rate[EMOTION_VSM_MAX_TARGETS];
    uint8_t heart_rate_count;
    float heart_rate[EMOTION_VSM_MAX_TARGETS];
    uint32_t last_update_ms;
    uint32_t sequence;
    bool phase_valid;
    emotion_vsm_phase_t latest_phase;
} emotion_vsm_state_t;

/**
 * Callback invoked for each parsed 0x0A13 phase sample.
 * Can be used by custom ESP32-side heart-rate / breath-rate / sleep algorithms.
 */
typedef void (*emotion_vsm_phase_cb_t)(const emotion_vsm_phase_t *sample,
                                       void *user_ctx);

/** Register the VSM frame parser with emotion_radar. */
esp_err_t emotion_vsm_init(void);

/** Unregister the VSM frame parser from emotion_radar. */
esp_err_t emotion_vsm_deinit(void);

/** Clear cached VSM vital-sign values and phase history. */
esp_err_t emotion_vsm_reset(void);

/** Read the latest VSM vital-sign snapshot (valid = occupied && fresh). */
esp_err_t emotion_vsm_get_state(emotion_vsm_state_t *state);

/**
 * Copy chronological VSM phase samples with sample.seq > since_seq.
 * Returns the number of samples written to out.
 */
size_t emotion_vsm_read_phase_since(uint32_t since_seq,
                                    emotion_vsm_phase_t *out,
                                    size_t max_samples,
                                    uint32_t *out_latest_seq);

/** Register a consumer callback for live 0x0A13 phase samples (NULL to clear). */
esp_err_t emotion_vsm_register_phase_callback(emotion_vsm_phase_cb_t cb,
                                              void *user_ctx);

#ifdef __cplusplus
}
#endif
