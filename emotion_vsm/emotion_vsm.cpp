#include "emotion_vsm.h"

#include <cmath>
#include <cstring>

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "emotion_radar.h"

namespace {

constexpr char kTag[] = "emotion_vsm";

constexpr uint16_t kPresenceFrame = 0x0A0A;
constexpr uint16_t kVsmPhaseFrame = 0x0A13;
constexpr uint16_t kVsmBreathRateFrame = 0x0A14;
constexpr uint16_t kVsmHeartRateFrame = 0x0A15;

#ifdef CONFIG_EMOTION_VSM_DATA_TIMEOUT_MS
constexpr uint32_t kDataTimeoutMs = CONFIG_EMOTION_VSM_DATA_TIMEOUT_MS;
#else
constexpr uint32_t kDataTimeoutMs = 10000;
#endif

portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
bool s_initialized = false;
bool s_raw_presence = false;

float s_breath_rate[EMOTION_VSM_MAX_TARGETS] = {};
uint8_t s_breath_rate_count = 0;
float s_heart_rate[EMOTION_VSM_MAX_TARGETS] = {};
uint8_t s_heart_rate_count = 0;
TickType_t s_last_tick = 0;
uint32_t s_last_update_ms = 0;
uint32_t s_sequence = 0;

emotion_vsm_phase_t s_phase_ring[EMOTION_VSM_PHASE_HISTORY_LEN] = {};
size_t s_phase_write_idx = 0;
size_t s_phase_count = 0;
uint32_t s_phase_seq = 0;

emotion_vsm_phase_cb_t s_phase_cb = nullptr;
void *s_phase_cb_ctx = nullptr;

void vsm_frame_handler(uint16_t type, const uint8_t *payload, size_t size, void *)
{
    if (payload == nullptr) {
        return;
    }

    if (type == kPresenceFrame && size >= 4U * sizeof(int32_t)) {
        int32_t areas[4] = {};
        std::memcpy(areas, payload, sizeof(areas));
        const bool any_present = (areas[0] != 0) || (areas[1] != 0) ||
                                 (areas[2] != 0) || (areas[3] != 0);
        portENTER_CRITICAL(&s_lock);
        s_raw_presence = any_present;
        portEXIT_CRITICAL(&s_lock);
        return;
    }

    if (type == kVsmBreathRateFrame) {
        if (size > 0 && size <= EMOTION_VSM_MAX_TARGETS * sizeof(float) &&
            (size % sizeof(float)) == 0) {
            const size_t count = size / sizeof(float);
            float values[EMOTION_VSM_MAX_TARGETS] = {};
            for (size_t i = 0; i < count; ++i) {
                float v = 0.0F;
                std::memcpy(&v, payload + i * sizeof(float), sizeof(float));
                values[i] = std::isfinite(v) ? v : 0.0F;
            }
            const TickType_t now = xTaskGetTickCount();
            const uint32_t now_ms = static_cast<uint32_t>(pdTICKS_TO_MS(now));
            portENTER_CRITICAL(&s_lock);
            std::memcpy(s_breath_rate, values, sizeof(s_breath_rate));
            s_breath_rate_count = static_cast<uint8_t>(count);
            s_last_tick = now | 1U;
            s_last_update_ms = now_ms;
            ++s_sequence;
            portEXIT_CRITICAL(&s_lock);
        }
        return;
    }

    if (type == kVsmHeartRateFrame) {
        if (size > 0 && size <= EMOTION_VSM_MAX_TARGETS * sizeof(float) &&
            (size % sizeof(float)) == 0) {
            const size_t count = size / sizeof(float);
            float values[EMOTION_VSM_MAX_TARGETS] = {};
            for (size_t i = 0; i < count; ++i) {
                float v = 0.0F;
                std::memcpy(&v, payload + i * sizeof(float), sizeof(float));
                values[i] = std::isfinite(v) ? v : 0.0F;
            }
            const TickType_t now = xTaskGetTickCount();
            const uint32_t now_ms = static_cast<uint32_t>(pdTICKS_TO_MS(now));
            portENTER_CRITICAL(&s_lock);
            std::memcpy(s_heart_rate, values, sizeof(s_heart_rate));
            s_heart_rate_count = static_cast<uint8_t>(count);
            s_last_tick = now | 1U;
            s_last_update_ms = now_ms;
            ++s_sequence;
            portEXIT_CRITICAL(&s_lock);
        }
        return;
    }

    if (type == kVsmPhaseFrame && size == 3U * sizeof(float)) {
        float raw[3] = {};
        std::memcpy(raw, payload, sizeof(raw));
        const uint32_t now_ms = static_cast<uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount()));

        emotion_vsm_phase_t sample = {};
        emotion_vsm_phase_cb_t cb = nullptr;
        void *cb_ctx = nullptr;

        portENTER_CRITICAL(&s_lock);
        sample.seq = ++s_phase_seq;
        sample.timestamp_ms = now_ms;
        sample.total_phase = std::isfinite(raw[0]) ? raw[0] : 0.0F;
        sample.breath_phase = std::isfinite(raw[1]) ? raw[1] : 0.0F;
        sample.heart_phase = std::isfinite(raw[2]) ? raw[2] : 0.0F;
        s_phase_ring[s_phase_write_idx] = sample;
        s_phase_write_idx = (s_phase_write_idx + 1U) % EMOTION_VSM_PHASE_HISTORY_LEN;
        if (s_phase_count < EMOTION_VSM_PHASE_HISTORY_LEN) {
            ++s_phase_count;
        }
        cb = s_phase_cb;
        cb_ctx = s_phase_cb_ctx;
        portEXIT_CRITICAL(&s_lock);

        if (cb != nullptr) {
            cb(&sample, cb_ctx);
        }
    }
}

}  // namespace

extern "C" esp_err_t emotion_vsm_init(void)
{
    portENTER_CRITICAL(&s_lock);
    const bool already = s_initialized;
    s_initialized = true;
    portEXIT_CRITICAL(&s_lock);

    if (already) {
        return ESP_OK;
    }

    const esp_err_t err = emotion_radar_register_raw_frame_callback(vsm_frame_handler, nullptr);
    if (err != ESP_OK) {
        portENTER_CRITICAL(&s_lock);
        s_initialized = false;
        portEXIT_CRITICAL(&s_lock);
        ESP_LOGE(kTag, "failed to register radar frame callback: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(kTag, "VSM parser initialized (timeout=%u ms, phase_ring=%u)",
             static_cast<unsigned>(kDataTimeoutMs),
             static_cast<unsigned>(EMOTION_VSM_PHASE_HISTORY_LEN));
    return ESP_OK;
}

extern "C" esp_err_t emotion_vsm_deinit(void)
{
    portENTER_CRITICAL(&s_lock);
    const bool was_init = s_initialized;
    s_initialized = false;
    portEXIT_CRITICAL(&s_lock);

    if (!was_init) {
        return ESP_OK;
    }
    return emotion_radar_register_raw_frame_callback(nullptr, nullptr);
}

extern "C" esp_err_t emotion_vsm_reset(void)
{
    portENTER_CRITICAL(&s_lock);
    s_raw_presence = false;
    std::memset(s_breath_rate, 0, sizeof(s_breath_rate));
    s_breath_rate_count = 0;
    std::memset(s_heart_rate, 0, sizeof(s_heart_rate));
    s_heart_rate_count = 0;
    s_last_tick = 0;
    s_last_update_ms = 0;
    s_sequence = 0;
    std::memset(s_phase_ring, 0, sizeof(s_phase_ring));
    s_phase_write_idx = 0;
    s_phase_count = 0;
    s_phase_seq = 0;
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}

extern "C" esp_err_t emotion_vsm_get_state(emotion_vsm_state_t *state)
{
    if (state == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    std::memset(state, 0, sizeof(*state));

    emotion_radar_state_t radar_state = {};
    const bool has_radar = (emotion_radar_get_state(&radar_state) == ESP_OK);

    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&s_lock);
    const bool occupied = (has_radar && radar_state.occupied) || s_raw_presence;
    const bool fresh = (s_last_tick != 0) &&
                       ((now - s_last_tick) <= pdMS_TO_TICKS(kDataTimeoutMs));
    state->valid = occupied && fresh;
    state->breath_rate_count = s_breath_rate_count;
    std::memcpy(state->breath_rate, s_breath_rate, sizeof(state->breath_rate));
    state->heart_rate_count = s_heart_rate_count;
    std::memcpy(state->heart_rate, s_heart_rate, sizeof(state->heart_rate));
    state->last_update_ms = s_last_update_ms;
    state->sequence = s_sequence;
    if (s_phase_count > 0) {
        const size_t latest_idx =
            (s_phase_write_idx + EMOTION_VSM_PHASE_HISTORY_LEN - 1U) %
            EMOTION_VSM_PHASE_HISTORY_LEN;
        state->phase_valid = true;
        state->latest_phase = s_phase_ring[latest_idx];
    }
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}

extern "C" size_t emotion_vsm_read_phase_since(uint32_t since_seq,
                                               emotion_vsm_phase_t *out,
                                               size_t max_samples,
                                               uint32_t *out_latest_seq)
{
    size_t copied = 0;
    portENTER_CRITICAL(&s_lock);
    if (out_latest_seq != nullptr) {
        *out_latest_seq = s_phase_seq;
    }
    if (out != nullptr && max_samples > 0 && s_phase_count > 0) {
        const size_t oldest_idx =
            (s_phase_write_idx + EMOTION_VSM_PHASE_HISTORY_LEN - s_phase_count) %
            EMOTION_VSM_PHASE_HISTORY_LEN;
        for (size_t i = 0; i < s_phase_count && copied < max_samples; ++i) {
            const size_t idx = (oldest_idx + i) % EMOTION_VSM_PHASE_HISTORY_LEN;
            if (s_phase_ring[idx].seq > since_seq) {
                out[copied++] = s_phase_ring[idx];
            }
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return copied;
}

extern "C" esp_err_t emotion_vsm_register_phase_callback(emotion_vsm_phase_cb_t cb,
                                                         void *user_ctx)
{
    portENTER_CRITICAL(&s_lock);
    s_phase_cb = cb;
    s_phase_cb_ctx = (cb != nullptr) ? user_ctx : nullptr;
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}
