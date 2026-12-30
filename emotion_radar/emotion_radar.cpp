#include "emotion_radar.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <inttypes.h>

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <nvs.h>

#include "emotion_event_bus.h"
#include "emotion_nvs.h"
#if CONFIG_EMOTION_RADAR_PEOPLE_COUNTER
#include "emotion_radar_counter.h"
#endif
#include "emotion_radar_protocol.h"
#include "emotion_radar_spi.h"
#include "psram_ringbuf.h"
namespace {
using emotion_radar_proto::checksum;
using emotion_radar_proto::kPointCloudFrame;
using emotion_radar_proto::kRangeFftFrame;
using emotion_radar_proto::kSetOutputIntervalFrame;
using emotion_radar_proto::read_be16;
using emotion_radar_proto::wire_header_t;
using emotion_radar_proto::write_be16;
constexpr char kTag[] = "emotion_radar";
constexpr gpio_num_t kTxGpio = GPIO_NUM_6;
constexpr gpio_num_t kRxGpio = GPIO_NUM_7;
constexpr gpio_num_t kPowerGpio = GPIO_NUM_5;
constexpr uint16_t kStartupVersionFrame = 0x0100;
constexpr uint16_t kTargetFrame = 0x0A04;
constexpr uint16_t kPresenceFrame = 0x0A0A;
constexpr uint16_t kNoiseAreaResponseFrame = 0x0A0B;
constexpr uint16_t kDetectAreaResponseFrame = 0x0A0C;
constexpr uint16_t kSensitivityResponseFrame = 0x0A0E;
constexpr uint16_t kTriggerSpeedResponseFrame = 0x0A0F;
constexpr uint16_t kZRangeResponseFrame = 0x0A10;
constexpr uint16_t kInstallModeResponseFrame = 0x0A11;
constexpr uint16_t kSetControlFrame = 0x0201;
constexpr uint16_t kSetAreaFrame = 0x0202;
constexpr uint16_t kSetZRangeFrame = 0x0204;
constexpr uint16_t kFirmwareUpgradeFrame = 0x3000;
constexpr uint16_t kFirmwareVersionFrame = 0xFFFF;
constexpr size_t kDriverRxBufferSize = 4096;
constexpr size_t kRxRingSize = 4096;
constexpr size_t kFrameBufferSize = 4096;
constexpr size_t kXmodemBlockSize = 128;
constexpr uint8_t kXmodemSoh = 0x01;
constexpr uint8_t kXmodemEot = 0x04;
constexpr uint8_t kXmodemAck = 0x06;
constexpr uint8_t kXmodemNak = 0x15;
constexpr uint8_t kXmodemCan = 0x18;
constexpr uint8_t kXmodemCtrlZ = 0x1A;
constexpr unsigned kXmodemMaxRetransmissions = 25;
constexpr EventBits_t kVersionReceivedBit = BIT0;
constexpr EventBits_t kReaderPausedBit = BIT1;
constexpr EventBits_t kBootloaderSyncBit = BIT2;
constexpr EventBits_t kAppFrameReceivedBit = BIT3;
constexpr uint32_t kSilentBootloaderWaitMs = 15000;
constexpr uint32_t kFreshBootloaderSyncWindowMs = 1500;
constexpr uint32_t kAppProbeWaitMs = 2500;
constexpr int kBootloaderBaud = 115200;
constexpr int kAppBaud = CONFIG_EMOTION_RADAR_BAUD;
constexpr uint32_t kVersionRecordMagic = 0x52564452; // "RDVR"
constexpr uint32_t kUpgradeJournalMagic = 0x52445746; // "FWDR"
constexpr uint8_t kMaxPersistentUpgradeAttempts = 3;
constexpr float kTargetXMin = -3.0F;
constexpr float kTargetXMax = 3.0F;
constexpr float kTargetYMin = 0.0F;
constexpr float kTargetYMax = 6.0F;

enum control_request_t : uint32_t {
    kSetAutoNoiseArea = 0x01,
    kGetNoiseDetectArea = 0x02,
    kCleanNoiseArea = 0x03,
    kOpenPointCloud = 0x06,
    kSetLowSensitivity = 0x0A,
    kSetMediumSensitivity = 0x0B,
    kSetHighSensitivity = 0x0C,
    kGetSensitivity = 0x0D,
    kSetLowTriggerSpeed = 0x0E,
    kSetMediumTriggerSpeed = 0x0F,
    kSetHighTriggerSpeed = 0x10,
    kGetTriggerSpeed = 0x11,
    kGetZRange = 0x12,
    kSetInstallTop = 0x13,
    kSetInstallSide = 0x14,
    kGetInstallMode = 0x15,
    kSetNoPresence = 0x1A,
};

struct __attribute__((packed)) target_t {
    float x;
    float y;
    float z;
    int32_t dop_idx;
};

struct __attribute__((packed)) target_legacy_t {
    float x;
    float y;
    float z;
    int32_t dop_idx;
    int32_t cluster_id;
};

struct __attribute__((packed)) target_v5_t {
    float x;
    float y;
    float z;
    int32_t track_id;
    float aux0;
    float aux1;  // velocity
};

struct __attribute__((packed)) point_v5_t {
    float x;
    float y;
    float z;
    int32_t cluster_id;
    float aux0;
    float velocity;
};

static_assert(sizeof(target_t) == 16, "current Andar 0x0A04 target is xyz + dop_idx");
static_assert(sizeof(point_v5_t) == 24, "project-5 0x0A08 point is 24 bytes");
static_assert(sizeof(target_legacy_t) == 20, "legacy Andar 0x0A04 target also carried cluster_id");
static_assert(sizeof(target_v5_t) == 24, "project-5 0x0A04 target is 24 bytes");

struct __attribute__((packed)) presence_frame_t {
    int32_t area[4];
};

struct __attribute__((packed)) radar_version_payload_t {
    uint8_t project;
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
};

// Keep the NVS representation independent of the public structure's bool
// representation and any compiler-inserted padding.
struct __attribute__((packed)) radar_version_record_t {
    uint32_t magic;
    uint8_t project;
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
};

struct __attribute__((packed)) radar_upgrade_journal_t {
    uint32_t magic;
    uint8_t project;
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
    uint8_t attempts;
};

static_assert(sizeof(radar_version_record_t) == 8, "unexpected radar version record layout");
static_assert(sizeof(radar_upgrade_journal_t) == 9, "unexpected radar upgrade journal layout");

TaskHandle_t s_task = nullptr;
uint8_t *s_frame_buffer = nullptr;
psram_ringbuf_t *s_rx_ring = nullptr;
emotion_radar_state_t s_state = {};
emotion_radar_live_frame_t *s_live_frame = nullptr;
emotion_radar_cloud_point_t *s_parsed_points = nullptr;
portMUX_TYPE s_live_frame_lock = portMUX_INITIALIZER_UNLOCKED;
emotion_radar_frame_cb_t s_frame_cb = nullptr;
void *s_frame_cb_ctx = nullptr;
portMUX_TYPE s_raw_frame_cb_lock = portMUX_INITIALIZER_UNLOCKED;
emotion_radar_raw_frame_cb_t s_raw_frame_cb = nullptr;
void *s_raw_frame_cb_ctx = nullptr;
int64_t s_last_target_frame_ms = 0;
bool s_uart_pc_logged = false;
bool s_uart_fft_logged = false;
float s_fft_scratch[EMOTION_RADAR_RANGE_FFT_BINS] = {};
emotion_radar_config_t s_config = {};
emotion_radar_version_t s_version = {};
bool s_received_valid_frame = false;
bool s_pir_detected = false;
bool s_upgrade_in_progress = false;
bool s_bootloader_waiting = false;
bool s_silent_bootloader_probe = false;
constexpr size_t kSilentRxSampleMax = 32;
uint32_t s_silent_rx_bytes = 0;
uint8_t s_silent_rx_sample[kSilentRxSampleMax] = {};
size_t s_silent_rx_sample_len = 0;
uint8_t s_bootloader_c_count = 0;
uint8_t s_bootloader_gap_count = 0;
uint8_t s_bootloader_sync_byte = 0;
TickType_t s_bootloader_sync_tick = 0;
bool s_product_upgrade_skipped = false;
bool s_version_observed = false;
bool s_saw_app_frame = false;
TickType_t s_last_app_frame_tick = 0;
TickType_t s_last_occupied_tick = 0;
TickType_t s_area_active_tick[4] = {};
TickType_t s_area_last_tick[4] = {};
bool s_presence[4] = {};
uint32_t s_presence_seq = 0;
portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_config_lock = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_version_lock = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t s_tx_mutex = nullptr;
SemaphoreHandle_t s_operation_mutex = nullptr;
EventGroupHandle_t s_version_events = nullptr;
uint16_t s_tx_id = 0;
int s_current_baud = CONFIG_EMOTION_RADAR_BAUD;

#if CONFIG_EMOTION_RADAR_EMBEDDED_FIRMWARE
extern const uint8_t radar_firmware_start[] asm("_binary_radar_bin_start");
extern const uint8_t radar_firmware_end[] asm("_binary_radar_bin_end");
#endif

uint16_t crc16_ccitt(const uint8_t *data, size_t size)
{
    uint16_t crc = 0;
    for (size_t index = 0; index < size; ++index) {
        crc ^= static_cast<uint16_t>(data[index]) << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000U) != 0 ? static_cast<uint16_t>((crc << 1) ^ 0x1021U) :
                static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

int compare_versions(const emotion_radar_version_t &left, const emotion_radar_version_t &right)
{
#if CONFIG_EMOTION_RADAR_IGNORE_PROJECT_MATCH
    const uint8_t lhs[] = {left.major, left.minor, left.patch};
    const uint8_t rhs[] = {right.major, right.minor, right.patch};
#else
    const uint8_t lhs[] = {left.project, left.major, left.minor, left.patch};
    const uint8_t rhs[] = {right.project, right.major, right.minor, right.patch};
#endif
    for (size_t index = 0; index < sizeof(lhs); ++index) {
        if (lhs[index] != rhs[index]) {
            return lhs[index] < rhs[index] ? -1 : 1;
        }
    }
    return 0;
}

bool same_version(const emotion_radar_version_t &left, const emotion_radar_version_t &right)
{
    return compare_versions(left, right) == 0;
}

void log_version(const char *prefix, const emotion_radar_version_t &version)
{
    ESP_LOGI(kTag, "%s project=%u version=%u.%u.%u", prefix,
             static_cast<unsigned>(version.project), static_cast<unsigned>(version.major),
             static_cast<unsigned>(version.minor), static_cast<unsigned>(version.patch));
}

void set_version(const radar_version_payload_t &payload, bool query_response)
{
    emotion_radar_version_t version = {
        payload.project, payload.major, payload.minor, payload.patch, true};
    const radar_version_record_t record = {
        kVersionRecordMagic, payload.project, payload.major, payload.minor, payload.patch};
    portENTER_CRITICAL(&s_version_lock);
    s_version = version;
    s_version_observed = true;
    portEXIT_CRITICAL(&s_version_lock);
    if (query_response && s_version_events != nullptr) {
        xEventGroupSetBits(s_version_events, kVersionReceivedBit);
    }
    (void)emotion_nvs_set_blob(EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_VERSION,
                               &record, sizeof(record));
    log_version("radar version received:", version);
}

void load_version_cache()
{
    radar_version_record_t record = {};
    size_t size = sizeof(record);
    if (emotion_nvs_get_blob(EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_VERSION,
                             &record, &size) == ESP_OK && size == sizeof(record) &&
        record.magic == kVersionRecordMagic) {
        const emotion_radar_version_t version = {
            record.project, record.major, record.minor, record.patch, true};
        portENTER_CRITICAL(&s_version_lock);
        s_version = version;
        s_version_observed = true;
        portEXIT_CRITICAL(&s_version_lock);
        log_version("cached radar version:", version);
    }
}

emotion_radar_version_t copy_version()
{
    emotion_radar_version_t version = {};
    portENTER_CRITICAL(&s_version_lock);
    version = s_version;
    portEXIT_CRITICAL(&s_version_lock);
    return version;
}

bool radar_supports_host_config()
{
#if CONFIG_EMOTION_RADAR_SKIP_UART_CONFIG_SYNC
    return false;
#else
    const emotion_radar_version_t current = copy_version();
    if (current.valid) {
        return current.project != 5;
    }
    return CONFIG_EMOTION_RADAR_FIRMWARE_PROJECT != 5;
#endif
}

void set_upgrade_flag(bool in_progress)
{
    portENTER_CRITICAL(&s_version_lock);
    s_upgrade_in_progress = in_progress;
    portEXIT_CRITICAL(&s_version_lock);
}

bool upgrade_flag()
{
    bool in_progress = false;
    portENTER_CRITICAL(&s_version_lock);
    in_progress = s_upgrade_in_progress;
    portEXIT_CRITICAL(&s_version_lock);
    return in_progress;
}

void set_bootloader_waiting(bool waiting)
{
    portENTER_CRITICAL(&s_version_lock);
    s_bootloader_waiting = waiting;
    if (!waiting) {
        s_bootloader_c_count = 0;
        s_bootloader_gap_count = 0;
        s_bootloader_sync_byte = 0;
        s_bootloader_sync_tick = 0;
    }
    portEXIT_CRITICAL(&s_version_lock);
}

void set_silent_bootloader_probe(bool enabled)
{
    portENTER_CRITICAL(&s_version_lock);
    s_silent_bootloader_probe = enabled;
    portEXIT_CRITICAL(&s_version_lock);
}

bool silent_bootloader_probe()
{
    bool enabled = false;
    portENTER_CRITICAL(&s_version_lock);
    enabled = s_silent_bootloader_probe;
    portEXIT_CRITICAL(&s_version_lock);
    return enabled;
}

void mark_bootloader_sync_byte(uint8_t byte)
{
    portENTER_CRITICAL(&s_version_lock);
    s_bootloader_waiting = true;
    s_bootloader_c_count = 3;
    s_bootloader_gap_count = 0;
    s_bootloader_sync_byte = byte;
    s_bootloader_sync_tick = xTaskGetTickCount();
    portEXIT_CRITICAL(&s_version_lock);
    if (s_version_events != nullptr) {
        xEventGroupSetBits(s_version_events, kBootloaderSyncBit);
    }
}

bool take_recent_bootloader_crc_sync(uint32_t window_ms)
{
    bool fresh_crc = false;
    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&s_version_lock);
    if (s_bootloader_sync_byte == 'C' &&
        (now - s_bootloader_sync_tick) <= pdMS_TO_TICKS(window_ms)) {
        s_bootloader_sync_byte = 0;
        fresh_crc = true;
    }
    portEXIT_CRITICAL(&s_version_lock);
    return fresh_crc;
}

bool note_bootloader_request_byte()
{
    bool became_waiting = false;
    portENTER_CRITICAL(&s_version_lock);
    if (s_bootloader_c_count < 3) {
        ++s_bootloader_c_count;
    }
    s_bootloader_gap_count = 0;
    // A real bootloader repeats XMODEM 'C'. One stray byte between frames is
    // ignored; a few intervening bytes are tolerated by the caller's window.
    if (!s_bootloader_waiting && s_bootloader_c_count >= 3) {
        s_bootloader_waiting = true;
        s_bootloader_sync_byte = 'C';
        s_bootloader_sync_tick = xTaskGetTickCount();
        became_waiting = true;
    }
    portEXIT_CRITICAL(&s_version_lock);
    if (became_waiting && s_version_events != nullptr) {
        xEventGroupSetBits(s_version_events, kBootloaderSyncBit);
    }
    return became_waiting;
}

void note_bootloader_gap_byte()
{
    portENTER_CRITICAL(&s_version_lock);
    if (s_bootloader_c_count == 0 || s_bootloader_waiting) {
        s_bootloader_gap_count = 0;
        portEXIT_CRITICAL(&s_version_lock);
        return;
    }
    // Allow a few non-C bytes between the three XMODEM requests. A longer
    // stream is ordinary UART data and must not accumulate across time.
    if (++s_bootloader_gap_count > 8) {
        s_bootloader_c_count = 0;
        s_bootloader_gap_count = 0;
    }
    portEXIT_CRITICAL(&s_version_lock);
}

bool bootloader_waiting()
{
    bool waiting = false;
    portENTER_CRITICAL(&s_version_lock);
    waiting = s_bootloader_waiting;
    portEXIT_CRITICAL(&s_version_lock);
    return waiting;
}

void note_application_frame()
{
    portENTER_CRITICAL(&s_version_lock);
    s_saw_app_frame = true;
    s_last_app_frame_tick = xTaskGetTickCount();
    s_bootloader_waiting = false;
    s_bootloader_c_count = 0;
    s_bootloader_gap_count = 0;
    s_bootloader_sync_byte = 0;
    s_bootloader_sync_tick = 0;
    portEXIT_CRITICAL(&s_version_lock);
    if (s_version_events != nullptr) {
        xEventGroupSetBits(s_version_events, kAppFrameReceivedBit);
    }
}

void begin_silent_bootloader_probe()
{
    portENTER_CRITICAL(&s_version_lock);
    s_silent_rx_bytes = 0;
    s_silent_rx_sample_len = 0;
    s_silent_bootloader_probe = true;
    portEXIT_CRITICAL(&s_version_lock);
    if (s_version_events != nullptr) {
        xEventGroupClearBits(s_version_events, kBootloaderSyncBit | kAppFrameReceivedBit);
    }
}

void record_silent_rx_byte(uint8_t byte)
{
    portENTER_CRITICAL(&s_version_lock);
    if (s_silent_bootloader_probe) {
        ++s_silent_rx_bytes;
        if (s_silent_rx_sample_len < kSilentRxSampleMax) {
            s_silent_rx_sample[s_silent_rx_sample_len++] = byte;
        }
    }
    portEXIT_CRITICAL(&s_version_lock);
}

void log_silent_probe_summary(const char *stage, uint32_t timeout_ms)
{
    uint32_t raw_bytes = 0;
    uint8_t sample[kSilentRxSampleMax] = {};
    size_t sample_len = 0;
    portENTER_CRITICAL(&s_version_lock);
    raw_bytes = s_silent_rx_bytes;
    sample_len = s_silent_rx_sample_len;
    if (sample_len > 0) {
        std::memcpy(sample, s_silent_rx_sample, sample_len);
    }
    portEXIT_CRITICAL(&s_version_lock);
    ESP_LOGW(kTag, "%s timed out (%u ms): raw_rx_bytes=%" PRIu32,
             stage, static_cast<unsigned>(timeout_ms), raw_bytes);
    if (sample_len > 0) {
        ESP_LOG_BUFFER_HEX_LEVEL(kTag, sample, sample_len, ESP_LOG_WARN);
    }
}

EventBits_t finish_silent_bootloader_wait(uint32_t timeout_ms)
{
    if (s_version_events == nullptr) {
        set_silent_bootloader_probe(false);
        return 0;
    }
    if (bootloader_waiting()) {
        set_silent_bootloader_probe(false);
        return kBootloaderSyncBit;
    }
    const EventBits_t bits = xEventGroupWaitBits(
        s_version_events, kBootloaderSyncBit | kAppFrameReceivedBit,
        pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms));
    set_silent_bootloader_probe(false);
    return bits;
}

bool application_recently_active(uint32_t window_ms)
{
    bool seen = false;
    TickType_t last = 0;
    portENTER_CRITICAL(&s_version_lock);
    seen = s_saw_app_frame;
    last = s_last_app_frame_tick;
    portEXIT_CRITICAL(&s_version_lock);
    if (!seen) {
        return false;
    }
    return (xTaskGetTickCount() - last) <= pdMS_TO_TICKS(window_ms);
}

emotion_radar_version_t embedded_version()
{
    emotion_radar_version_t version = {
        static_cast<uint8_t>(CONFIG_EMOTION_RADAR_FIRMWARE_PROJECT),
        static_cast<uint8_t>(CONFIG_EMOTION_RADAR_FIRMWARE_MAJOR),
        static_cast<uint8_t>(CONFIG_EMOTION_RADAR_FIRMWARE_MINOR),
        static_cast<uint8_t>(CONFIG_EMOTION_RADAR_FIRMWARE_PATCH), true};
    return version;
}

emotion_radar_config_t default_config()
{
    emotion_radar_config_t config = {};
    config.sensitivity = 2;
    config.trigger_speed = 2;
    config.install_mode = 1;
    config.auto_noise_area = 2;
    config.height = 100;
    config.delay_seconds = 60;
    config.delay_seconds1 = 60;
    config.delay_seconds2 = 60;
    config.delay_seconds3 = 60;
    config.z_min = -2.0F;
    config.z_max = 2.0F;
    for (size_t area = 0; area < 4; ++area) {
        config.duration_seconds[area] = 60;
        config.noise_area[area].z_min = -6.0F;
        config.noise_area[area].z_max = 6.0F;
    }
    return config;
}

bool valid_area(const emotion_radar_area_t &area)
{
    return std::isfinite(area.x_min) && std::isfinite(area.x_max) &&
        std::isfinite(area.y_min) && std::isfinite(area.y_max) &&
        std::isfinite(area.z_min) && std::isfinite(area.z_max) &&
        area.x_min <= area.x_max && area.y_min <= area.y_max && area.z_min <= area.z_max;
}

bool valid_config(const emotion_radar_config_t &config)
{
    if (config.sensitivity > 2 || config.trigger_speed > 2 || config.install_mode > 1 ||
        config.auto_noise_area > 4 || !std::isfinite(config.z_min) ||
        !std::isfinite(config.z_max) || config.z_min >= config.z_max ||
        config.z_min < -20.0F || config.z_max > 20.0F) {
        return false;
    }
    for (size_t area = 0; area < 4; ++area) {
        if (config.duration_seconds[area] > 64800 ||
            config.active_duration_seconds[area] > 64800 ||
            !valid_area(config.noise_area[area]) || !valid_area(config.detect_area[area])) {
            return false;
        }
        for (size_t row = 0; row < 10; ++row) {
            if ((config.detect_grids[area][row] & ~0x03FFU) != 0) {
                return false;
            }
        }
    }
    for (uint32_t timeframe : config.timeframe_minutes) {
        if (timeframe > 1440) {
            return false;
        }
    }
    return true;
}

esp_err_t persist_config(const emotion_radar_config_t &config)
{
    return emotion_storage_save_radar_config(&config);
}

bool load_legacy_config(emotion_radar_config_t *config)
{
    emotion_radar_config_t migrated = *config;
    if (emotion_storage_load_legacy_radar_config(&migrated) != ESP_OK) {
        return false;
    }
    if (!valid_config(migrated)) {
        return false;
    }
    *config = migrated;
    return true;
}

void load_config()
{
    /* Two full configs are several kilobytes. Factory calls this from the
       16 KB product_test task; keep them off that stack. */
    auto *config = static_cast<emotion_radar_config_t *>(heap_caps_malloc(sizeof(emotion_radar_config_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    auto *saved = static_cast<emotion_radar_config_t *>(heap_caps_malloc(sizeof(emotion_radar_config_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (config == nullptr || saved == nullptr) {
        heap_caps_free(config);
        heap_caps_free(saved);
        ESP_LOGE(kTag, "radar config load out of memory");
        return;
    }
    *config = default_config();
    std::memset(saved, 0, sizeof(*saved));
    const esp_err_t err = emotion_storage_load_radar_config(saved);
    if (err == ESP_OK && valid_config(*saved)) {
        *config = *saved;
        ESP_LOGI(kTag, "loaded radar configuration from NVS");
    } else {
        if (err != ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGW(kTag, "invalid radar configuration; restoring defaults");
        }
        if (load_legacy_config(config)) {
            ESP_LOGI(kTag, "migrated legacy radar configuration from NVS");
        }
        const esp_err_t save_err = persist_config(*config);
        if (save_err != ESP_OK) {
            ESP_LOGW(kTag, "failed to save default radar configuration: %s",
                     esp_err_to_name(save_err));
        }
    }
    portENTER_CRITICAL(&s_config_lock);
    s_config = *config;
    portEXIT_CRITICAL(&s_config_lock);
    heap_caps_free(config);
    heap_caps_free(saved);
}

esp_err_t send_frame_unlocked(uint16_t type, const void *payload, size_t payload_size)
{
    if (payload_size > 128 || (payload_size > 0 && payload == nullptr)) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t frame[sizeof(wire_header_t) + 128 + 1] = {};
    auto *header = reinterpret_cast<wire_header_t *>(frame);
    header->sof = 0x01;

    write_be16(header->id, s_tx_id++);
    write_be16(header->len, static_cast<uint16_t>(payload_size));
    write_be16(header->type, type);
    header->header_checksum = checksum(frame, sizeof(wire_header_t) - 1);
    if (payload_size > 0) {
        std::memcpy(frame + sizeof(wire_header_t), payload, payload_size);
    }
    frame[sizeof(wire_header_t) + payload_size] =
        checksum(frame + sizeof(wire_header_t), payload_size);
    const size_t frame_size = sizeof(wire_header_t) + payload_size + 1;
    const int written = uart_write_bytes(static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART),
                                         frame, frame_size);
    esp_err_t err = written == static_cast<int>(frame_size) ? ESP_OK : ESP_FAIL;
    if (err == ESP_OK) {
        err = uart_wait_tx_done(static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART),
                                pdMS_TO_TICKS(200));
    }
    return err;
}

esp_err_t send_frame(uint16_t type, const void *payload, size_t payload_size)
{
    if (s_tx_mutex == nullptr || s_operation_mutex == nullptr || upgrade_flag() ||
        bootloader_waiting()) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_operation_mutex, portMAX_DELAY);
    if (upgrade_flag() || bootloader_waiting()) {
        xSemaphoreGive(s_operation_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    const esp_err_t err = send_frame_unlocked(type, payload, payload_size);
    xSemaphoreGive(s_tx_mutex);
    xSemaphoreGive(s_operation_mutex);
    return err;
}

bool parse_version_payload(uint16_t type, const uint8_t *data, size_t size,
                           radar_version_payload_t *version)
{
    if (data == nullptr || version == nullptr) {
        return false;
    }
    if (type == kStartupVersionFrame) {
        // 0x0100 frames longer than a short version string are ordinary
        // application frames, not malformed version replies.
        if (size == 0 || size > 32) {
            return false;
        }
        char text[33] = {};
        std::memcpy(text, data, size);
        unsigned major = 0;
        unsigned minor = 0;
        unsigned patch = 0;
        if (std::sscanf(text, "%u.%u.%u", &major, &minor, &patch) != 3 ||
            major > UINT8_MAX || minor > UINT8_MAX || patch > UINT8_MAX) {
            return false;
        }
        const emotion_radar_version_t cached = copy_version();
        version->project = cached.valid ? cached.project : 0;
        version->major = static_cast<uint8_t>(major);
        version->minor = static_cast<uint8_t>(minor);
        version->patch = static_cast<uint8_t>(patch);
        return true;
    }
    if (size != sizeof(*version)) {
        return false;
    }
    std::memcpy(version, data, sizeof(*version));
    return true;
}

esp_err_t request_version_locked(uint32_t timeout_ms)
{
    if (s_version_events == nullptr || s_tx_mutex == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    xEventGroupClearBits(s_version_events, kVersionReceivedBit);
    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    const esp_err_t send_err = send_frame_unlocked(kFirmwareVersionFrame, nullptr, 0);
    xSemaphoreGive(s_tx_mutex);
    if (send_err != ESP_OK) {
        return send_err;
    }
    const EventBits_t bits = xEventGroupWaitBits(s_version_events, kVersionReceivedBit,
                                                  pdTRUE, pdFALSE,
                                                  pdMS_TO_TICKS(timeout_ms));
    return (bits & kVersionReceivedBit) != 0 ? ESP_OK : ESP_ERR_TIMEOUT;
}

bool load_upgrade_journal(radar_upgrade_journal_t *journal)
{
    if (journal == nullptr) {
        return false;
    }
    size_t size = sizeof(*journal);
    return emotion_nvs_get_blob(EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_UPGRADE,
                                journal, &size) == ESP_OK && size == sizeof(*journal) &&
        journal->magic == kUpgradeJournalMagic;
}

void clear_upgrade_journal()
{
    const esp_err_t err = emotion_nvs_delete_key(EMOTION_NVS_NS_RADAR,
                                                  EMOTION_NVS_KEY_RADAR_UPGRADE);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "failed to clear radar upgrade journal: %s", esp_err_to_name(err));
    }
}

esp_err_t record_upgrade_attempt(const emotion_radar_version_t &target)
{
    radar_upgrade_journal_t journal = {};
    const bool matching_journal = load_upgrade_journal(&journal) &&
        journal.project == target.project && journal.major == target.major &&
        journal.minor == target.minor && journal.patch == target.patch;
    if (!matching_journal) {
        journal = {};
    }
    if (matching_journal && journal.attempts >= kMaxPersistentUpgradeAttempts) {
        // dna_esp32 retries a stuck bootloader on every boot. Keep the journal for
        // diagnostics, but do not permanently disable recovery after interrupted
        // transfers — a power cycle must still be able to finish the upgrade.
        ESP_LOGW(kTag, "radar upgrade previously interrupted %u times; retrying",
                 static_cast<unsigned>(journal.attempts));
    }
    journal.magic = kUpgradeJournalMagic;
    journal.project = target.project;
    journal.major = target.major;
    journal.minor = target.minor;
    journal.patch = target.patch;
    if (journal.attempts < UINT8_MAX) {
        journal.attempts = static_cast<uint8_t>(journal.attempts + 1U);
    }
    const esp_err_t err = emotion_nvs_set_blob(EMOTION_NVS_NS_RADAR,
                                               EMOTION_NVS_KEY_RADAR_UPGRADE,
                                               &journal, sizeof(journal));
    if (err == ESP_OK) {
        ESP_LOGW(kTag, "radar upgrade attempt %u recorded",
                 static_cast<unsigned>(journal.attempts));
    }
    return err;
}

void flush_radar_rx()
{
    uart_flush_input(static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART));
    if (s_rx_ring != nullptr) {
        psram_ringbuf_clear(s_rx_ring);
    }
}

void set_radar_baud(int baud)
{
    const esp_err_t err = uart_set_baudrate(
        static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART),
        static_cast<uint32_t>(baud));
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "failed to set radar UART baud to %d: %s",
                 baud, esp_err_to_name(err));
        return;
    }
    flush_radar_rx();
    s_current_baud = baud;
    ESP_LOGI(kTag, "radar UART baud set to %d", baud);
}

bool drain_uart_to_ring(TickType_t timeout)
{
    if (s_rx_ring == nullptr) {
        return false;
    }
    const uart_port_t uart = static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART);
    const bool ring_empty = psram_ringbuf_count(s_rx_ring) == 0;
    if (ring_empty && timeout > 0) {
        uint8_t first = 0;
        if (uart_read_bytes(uart, &first, 1, timeout) != 1) {
            return false;
        }
        (void)psram_ringbuf_write(s_rx_ring, &first, 1);
    }
    uint8_t chunk[64] = {};
    int count = 0;
    while ((count = uart_read_bytes(uart, chunk, sizeof(chunk), 0)) > 0) {
        (void)psram_ringbuf_write(s_rx_ring, chunk, static_cast<size_t>(count));
    }
    return psram_ringbuf_count(s_rx_ring) > 0;
}

bool read_uart_byte(uint8_t *value, TickType_t timeout)
{
    if (value == nullptr) {
        return false;
    }
    if (psram_ringbuf_read(s_rx_ring, value, 1) == 1) {
        return true;
    }
    if (!drain_uart_to_ring(timeout)) {
        return false;
    }
    return psram_ringbuf_read(s_rx_ring, value, 1) == 1;
}

esp_err_t xmodem_transmit(const uint8_t *firmware, size_t firmware_size)
{
    if (firmware == nullptr || firmware_size == 0 || s_tx_mutex == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    const uart_port_t uart = static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART);
    uint8_t byte = 0;
    bool crc_mode = false;
    bool synchronized = false;
    const TickType_t start = xTaskGetTickCount();
    const TickType_t budget = pdMS_TO_TICKS(32000);
    unsigned unexpected = 0;
    // Do not flush here. dna_esp32 waits for the first 'C' after 0x3000; a
    // flush can drop the bootloader poll that already landed in the ring.
    if (take_recent_bootloader_crc_sync(kFreshBootloaderSyncWindowMs)) {
        crc_mode = true;
        synchronized = true;
        ESP_LOGI(kTag, "radar XMODEM synchronized from recent 'C' (CRC16)");
    } else {
        ESP_LOGI(kTag, "waiting for radar XMODEM sync");
        while (!synchronized) {
            const TickType_t elapsed = xTaskGetTickCount() - start;
            if (elapsed >= budget) {
                break;
            }
            TickType_t remaining = budget - elapsed;
            if (remaining > pdMS_TO_TICKS(2000)) {
                remaining = pdMS_TO_TICKS(2000);
            }
            if (!read_uart_byte(&byte, remaining)) {
                continue;
            }
            if (byte == 'C') {
                crc_mode = true;
                synchronized = true;
                break;
            }
            if (byte == kXmodemCan) {
                uint8_t second = 0;
                if (read_uart_byte(&second, pdMS_TO_TICKS(1000)) && second == kXmodemCan) {
                    (void)uart_write_bytes(uart, reinterpret_cast<const char *>(&kXmodemAck), 1);
                    return ESP_ERR_INVALID_STATE;
                }
                continue;
            }
            ++unexpected;
            if ((unexpected & 0x3FU) == 1U) {
                ESP_LOGW(kTag, "radar XMODEM sync skipped 0x%02x (count=%u)",
                         static_cast<unsigned>(byte), unexpected);
            }
        }
        if (!synchronized) {
            const uint8_t cancel[] = {kXmodemCan, kXmodemCan, kXmodemCan};
            (void)uart_write_bytes(uart, reinterpret_cast<const char *>(cancel), sizeof(cancel));
            ESP_LOGE(kTag, "radar bootloader did not send XMODEM sync after %u leftover bytes",
                     unexpected);
            return ESP_ERR_TIMEOUT;
        }
        ESP_LOGI(kTag, "radar XMODEM synchronized (%s), leftover=%u",
                 crc_mode ? "CRC16" : "checksum", unexpected);
    }

    uint8_t packet[kXmodemBlockSize + 5] = {};
    uint8_t packet_number = 1;
    size_t offset = 0;
    while (offset < firmware_size) {
        const size_t chunk = std::min(kXmodemBlockSize, firmware_size - offset);
        packet[0] = kXmodemSoh;
        packet[1] = packet_number;
        packet[2] = static_cast<uint8_t>(~packet_number);
        // Match the proven transmitter used by the original product: zero
        // padding with a single CTRL-Z marker immediately after image data.
        std::memset(packet + 3, 0, kXmodemBlockSize);
        std::memcpy(packet + 3, firmware + offset, chunk);
        if (chunk < kXmodemBlockSize) {
            packet[3 + chunk] = kXmodemCtrlZ;
        }
        const size_t checksum_offset = 3 + kXmodemBlockSize;
        size_t packet_size = 0;
        if (crc_mode) {
            const uint16_t crc = crc16_ccitt(packet + 3, kXmodemBlockSize);
            packet[checksum_offset] = static_cast<uint8_t>(crc >> 8);
            packet[checksum_offset + 1] = static_cast<uint8_t>(crc & 0xFF);
            packet_size = checksum_offset + 2;
        } else {
            uint8_t sum = 0;
            for (size_t index = 0; index < kXmodemBlockSize; ++index) {
                sum = static_cast<uint8_t>(sum + packet[3 + index]);
            }
            packet[checksum_offset] = sum;
            packet_size = checksum_offset + 1;
        }
        bool acknowledged = false;
        uint8_t last_byte = 0;
        bool got_byte = false;
        for (unsigned retry = 0; retry < kXmodemMaxRetransmissions; ++retry) {
            const int written = uart_write_bytes(uart, reinterpret_cast<const char *>(packet),
                                                 packet_size);
            if (written != static_cast<int>(packet_size)) {
                continue;
            }
            (void)uart_wait_tx_done(uart, pdMS_TO_TICKS(200));
            // dna_esp32 reads one reply byte, then discards the rest of the
            // UART ring. Flushing first would drop a fast ACK.
            if (!read_uart_byte(&byte, pdMS_TO_TICKS(1000))) {
                continue;
            }
            last_byte = byte;
            got_byte = true;
            flush_radar_rx();
            if (byte == kXmodemAck) {
                acknowledged = true;
                break;
            }
            if (byte == kXmodemCan) {
                uint8_t second = 0;
                if (read_uart_byte(&second, pdMS_TO_TICKS(1000)) && second == kXmodemCan) {
                    return ESP_ERR_INVALID_STATE;
                }
            }
            // NAK or another 'C' means the bootloader is still waiting; resend.
        }
        if (!acknowledged) {
            const uint8_t cancel[] = {kXmodemCan, kXmodemCan, kXmodemCan};
            (void)uart_write_bytes(uart, reinterpret_cast<const char *>(cancel), sizeof(cancel));
            if (got_byte) {
                ESP_LOGE(kTag, "radar XMODEM block %u failed; last byte=0x%02x",
                         static_cast<unsigned>(packet_number), static_cast<unsigned>(last_byte));
            } else {
                ESP_LOGE(kTag, "radar XMODEM block %u failed; no ACK",
                         static_cast<unsigned>(packet_number));
            }
            return ESP_FAIL;
        }
        offset += chunk;
        ++packet_number;
        if ((packet_number & 0x0FU) == 0 || offset == firmware_size) {
            ESP_LOGI(kTag, "radar upgrade transfer: %u/%u bytes",
                     static_cast<unsigned>(offset), static_cast<unsigned>(firmware_size));
        }
    }

    bool eot_ack = false;
    for (unsigned retry = 0; retry < 10; ++retry) {
        const int written = uart_write_bytes(uart, reinterpret_cast<const char *>(&kXmodemEot), 1);
        if (written != 1) {
            continue;
        }
        if (read_uart_byte(&byte, pdMS_TO_TICKS(2000)) && byte == kXmodemAck) {
            eot_ack = true;
            break;
        }
    }
    return eot_ack ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t send_control(control_request_t request)
{
    const uint32_t value = request;
    return send_frame(kSetControlFrame, &value, sizeof(value));
}

#if EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD
esp_err_t send_point_cloud_enable()
{
    if (s_product_upgrade_skipped || upgrade_flag() || bootloader_waiting()) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint32_t output_interval = 1;
    esp_err_t err = send_frame(kSetOutputIntervalFrame, &output_interval, sizeof(output_interval));
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    return send_control(kOpenPointCloud);
}
#endif

esp_err_t send_z_range(const emotion_radar_config_t &config)
{
    const float range[2] = {config.z_min, config.z_max};
    return send_frame(kSetZRangeFrame, range, sizeof(range));
}

esp_err_t send_areas(bool detect, const emotion_radar_area_t areas[4])
{
    esp_err_t first_error = ESP_OK;
    for (size_t index = 0; index < 4; ++index) {
        uint8_t payload[sizeof(uint32_t) + sizeof(emotion_radar_area_t)] = {};
        const uint32_t area_id = static_cast<uint32_t>((detect ? 4 : 0) + index);
        std::memcpy(payload, &area_id, sizeof(area_id));
        std::memcpy(payload + sizeof(area_id), &areas[index], sizeof(areas[index]));
        const esp_err_t err = send_frame(kSetAreaFrame, payload, sizeof(payload));
        if (first_error == ESP_OK && err != ESP_OK) {
            first_error = err;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return first_error;
}

bool areas_configured(const emotion_radar_area_t areas[4])
{
    const emotion_radar_area_t empty[4] = {};
    return std::memcmp(areas, empty, sizeof(empty)) != 0;
}

void record_tx_result(esp_err_t err, esp_err_t *first_error)
{
    if (*first_error == ESP_OK && err != ESP_OK) {
        *first_error = err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
}

esp_err_t send_config_to_radar(const emotion_radar_config_t &config,
                               const emotion_radar_config_t *previous)
{
    const bool force = previous == nullptr;
    esp_err_t first_error = ESP_OK;
    if (force || config.sensitivity != previous->sensitivity) {
        const control_request_t request = config.sensitivity == 0 ? kSetLowSensitivity :
            config.sensitivity == 1 ? kSetMediumSensitivity : kSetHighSensitivity;
        record_tx_result(send_control(request), &first_error);
        record_tx_result(send_control(kGetSensitivity), &first_error);
    }
    if (force || config.trigger_speed != previous->trigger_speed) {
        const control_request_t request = config.trigger_speed == 0 ? kSetLowTriggerSpeed :
            config.trigger_speed == 1 ? kSetMediumTriggerSpeed : kSetHighTriggerSpeed;
        record_tx_result(send_control(request), &first_error);
        record_tx_result(send_control(kGetTriggerSpeed), &first_error);
    }
    if (force || config.install_mode != previous->install_mode) {
        record_tx_result(send_control(config.install_mode == 0 ? kSetInstallTop : kSetInstallSide),
                         &first_error);
        record_tx_result(send_control(kGetInstallMode), &first_error);
    }
    if (force || config.z_min != previous->z_min || config.z_max != previous->z_max) {
        record_tx_result(send_z_range(config), &first_error);
        record_tx_result(send_control(kGetZRange), &first_error);
    }
    if ((force && config.auto_noise_area <= 1) ||
        (!force && config.auto_noise_area != previous->auto_noise_area)) {
        if (config.auto_noise_area == 0) {
            record_tx_result(send_control(kCleanNoiseArea), &first_error);
            record_tx_result(send_control(kGetNoiseDetectArea), &first_error);
        } else if (config.auto_noise_area == 1) {
            record_tx_result(send_control(kSetAutoNoiseArea), &first_error);
            record_tx_result(send_control(kGetNoiseDetectArea), &first_error);
        }
    }
    if ((config.auto_noise_area == 4) &&
        (force || std::memcmp(config.noise_area, previous->noise_area,
                              sizeof(config.noise_area)) != 0)) {
        record_tx_result(send_areas(false, config.noise_area), &first_error);
        record_tx_result(send_control(kGetNoiseDetectArea), &first_error);
    }
    if (areas_configured(config.detect_area) &&
        (force || std::memcmp(config.detect_area, previous->detect_area,
                              sizeof(config.detect_area)) != 0)) {
        record_tx_result(send_areas(true, config.detect_area), &first_error);
        record_tx_result(send_control(kGetNoiseDetectArea), &first_error);
    }
    return first_error;
}

bool read_exact(uint8_t *data, size_t size, TickType_t timeout)
{
    size_t received = 0;
    while (received < size) {
        const size_t got = psram_ringbuf_read(s_rx_ring, data + received, size - received);
        if (got > 0) {
            received += got;
            continue;
        }
        if (!drain_uart_to_ring(timeout)) {
            return false;
        }
    }
    return true;
}

void publish_state()
{
    emotion_radar_state_t state;
    portENTER_CRITICAL(&s_state_lock);
    state = s_state;
    portEXIT_CRITICAL(&s_state_lock);

    emotion_product_event_t event = {};
    event.type = EMOTION_EVENT_RADAR_STATE;
    event.data.radar.occupied = state.occupied;
    event.data.radar.target_count = state.target_count;
    std::memcpy(event.data.radar.area_occupied, state.area_occupied, sizeof(state.area_occupied));
    std::memcpy(event.data.radar.area_target_count, state.area_target_count,
                sizeof(state.area_target_count));
    static_assert(sizeof(event.data.radar.target_x) == sizeof(state.target_x),
                  "event bus radar target_x size mismatch");
    static_assert(sizeof(event.data.radar.target_y) == sizeof(state.target_y),
                  "event bus radar target_y size mismatch");
    static_assert(sizeof(event.data.radar.target_z) == sizeof(state.target_z),
                  "event bus radar target_z size mismatch");
    std::memcpy(event.data.radar.target_x, state.target_x, sizeof(state.target_x));
    std::memcpy(event.data.radar.target_y, state.target_y, sizeof(state.target_y));
    std::memcpy(event.data.radar.target_z, state.target_z, sizeof(state.target_z));
    (void)emotion_event_publish(&event);
}

emotion_radar_config_t copy_config()
{
    emotion_radar_config_t config;
    portENTER_CRITICAL(&s_config_lock);
    config = s_config;
    portEXIT_CRITICAL(&s_config_lock);
    return config;
}

bool target_in_working_volume(const target_t &target, const emotion_radar_config_t &config)
{
    return std::isfinite(target.x) && std::isfinite(target.y) && std::isfinite(target.z) &&
        target.x >= kTargetXMin && target.x <= kTargetXMax &&
        target.y >= kTargetYMin && target.y <= kTargetYMax &&
        target.z >= config.z_min && target.z <= config.z_max;
}

void expire_occupancy_if_needed()
{
    bool changed = false;
    const TickType_t now = xTaskGetTickCount();
    const emotion_radar_config_t config = copy_config();
    const TickType_t overall_hold = config.delay_seconds == 0 ? pdMS_TO_TICKS(500) :
        pdMS_TO_TICKS(static_cast<uint32_t>(config.delay_seconds) * 1000U);
    portENTER_CRITICAL(&s_state_lock);
    bool radar_presence = false;
    for (bool presence : s_presence) {
        radar_presence |= presence;
    }
    if (s_pir_detected && s_state.target_count == 0 && !radar_presence &&
        s_last_occupied_tick != 0 && now - s_last_occupied_tick >= overall_hold) {
        s_pir_detected = false;
        changed = true;
    }
    bool any_area_occupied = false;
    for (size_t area = 0; area < 4; ++area) {
        TickType_t area_hold = overall_hold;
        if (config.duration_seconds[area] != 0) {
            area_hold = pdMS_TO_TICKS(static_cast<uint32_t>(config.duration_seconds[area]) * 1000U);
        }
        if (s_state.area_occupied[area] && s_area_last_tick[area] != 0 &&
            now - s_area_last_tick[area] >= area_hold) {
            s_state.area_occupied[area] = false;
            changed = true;
        }
        any_area_occupied |= s_state.area_occupied[area];
    }
    const bool occupied = s_pir_detected || any_area_occupied;
    changed |= occupied != s_state.occupied;
    s_state.occupied = occupied;
    portEXIT_CRITICAL(&s_state_lock);
    if (changed) {
        ESP_LOGI(kTag, "occupancy hold state updated");
        publish_state();
    }
}

void apply_presence(const presence_frame_t *presence)
{
    bool changed = false;
    portENTER_CRITICAL(&s_state_lock);
    changed = !s_received_valid_frame;
    s_received_valid_frame = true;
    ++s_presence_seq;
    for (size_t i = 0; i < 4; ++i) {
        const bool occupied = presence->area[i] != 0;
        if (s_presence[i] != occupied) {
            changed = true;
        }
        s_presence[i] = occupied;
    }
    portEXIT_CRITICAL(&s_state_lock);
    if (changed) {
        publish_state();
    }
}

void copy_raw_presence(bool out[4], uint32_t *seq)
{
    portENTER_CRITICAL(&s_state_lock);
    for (size_t i = 0; i < 4; ++i) {
        out[i] = s_presence[i];
    }
    if (seq != nullptr) {
        *seq = s_presence_seq;
    }
    portEXIT_CRITICAL(&s_state_lock);
}

void notify_frame_callback()
{
    emotion_radar_frame_cb_t cb = nullptr;
    void *ctx = nullptr;
    portENTER_CRITICAL(&s_live_frame_lock);
    cb = s_frame_cb;
    ctx = s_frame_cb_ctx;
    portEXIT_CRITICAL(&s_live_frame_lock);
    if (cb != nullptr) {
        cb(ctx);
    }
}

void apply_point_cloud(const uint8_t *data, size_t size)
{
    if (data == nullptr || size < sizeof(uint32_t) || s_live_frame == nullptr ||
        s_parsed_points == nullptr) {
        return;
    }
    uint32_t raw_count = 0;
    std::memcpy(&raw_count, data, sizeof(raw_count));
    const size_t v5_size =
        sizeof(uint32_t) + static_cast<size_t>(raw_count) * sizeof(point_v5_t);
    const size_t legacy_size =
        sizeof(uint32_t) + static_cast<size_t>(raw_count) * sizeof(emotion_radar_point_t);
    size_t stride = 0;
    if (raw_count <= 256U) {
        if (size == v5_size) {
            stride = sizeof(point_v5_t);
        } else if (size == legacy_size) {
            stride = sizeof(emotion_radar_point_t);
        } else if (size >= v5_size) {
            stride = sizeof(point_v5_t);
        } else if (size >= legacy_size) {
            stride = sizeof(emotion_radar_point_t);
        }
    }
    if (stride == 0) {
        static TickType_t s_last_invalid_pc_log = 0;
        const TickType_t now = xTaskGetTickCount();
        if (s_last_invalid_pc_log == 0 || now - s_last_invalid_pc_log >= pdMS_TO_TICKS(5000)) {
            s_last_invalid_pc_log = now == 0 ? 1 : now;
            ESP_LOGW(kTag, "invalid point cloud payload: count=%" PRIu32 " size=%u", raw_count,
                     static_cast<unsigned>(size));
        }
        return;
    }

    if (!s_uart_pc_logged) {
        s_uart_pc_logged = true;
        ESP_LOGI(kTag, "UART 0x0A08 point cloud active: count=%" PRIu32 " stride=%u", raw_count,
                 static_cast<unsigned>(stride));
    }

    emotion_radar_cloud_point_t *parsed = s_parsed_points;
    uint16_t parsed_count = 0;
    const uint8_t *pts_ptr = data + sizeof(uint32_t);
    for (uint32_t i = 0; i < raw_count && parsed_count < EMOTION_RADAR_MAX_POINTS; ++i) {
        const uint8_t *entry = pts_ptr + static_cast<size_t>(i) * stride;
        if (stride == sizeof(point_v5_t)) {
            point_v5_t pt = {};
            std::memcpy(&pt, entry, sizeof(pt));
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
                continue;
            }
            parsed[parsed_count].x = pt.x;
            parsed[parsed_count].y = pt.y;
            parsed[parsed_count].z = pt.z;
            parsed[parsed_count].cluster_id = pt.cluster_id;
            parsed[parsed_count].velocity = std::isfinite(pt.velocity) ? pt.velocity : 0.0F;
            ++parsed_count;
        } else {
            emotion_radar_point_t pt = {};
            std::memcpy(&pt, entry, sizeof(pt));
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
                continue;
            }
            parsed[parsed_count].x = pt.x;
            parsed[parsed_count].y = pt.y;
            parsed[parsed_count].z = pt.z;
            parsed[parsed_count].cluster_id = pt.cluster_id;
            parsed[parsed_count].velocity = static_cast<float>(pt.dop_idx - 16) * 0.1808F;
            ++parsed_count;
        }
    }

    const int64_t now_ms = esp_timer_get_time() / 1000;
#if CONFIG_EMOTION_RADAR_PEOPLE_COUNTER
    emotion_radar_counter_on_point_cloud(parsed, parsed_count, now_ms);
#endif
    bool notify_now = false;
    portENTER_CRITICAL(&s_live_frame_lock);
    s_live_frame->point_count = parsed_count;
    if (parsed_count > 0) {
        std::memcpy(s_live_frame->points, parsed,
                    static_cast<size_t>(parsed_count) * sizeof(emotion_radar_cloud_point_t));
    }
    s_live_frame->timestamp_ms = now_ms;
    ++s_live_frame->seq;
    if (s_last_target_frame_ms == 0 || (now_ms - s_last_target_frame_ms) > 200) {
        notify_now = true;
    }
    portEXIT_CRITICAL(&s_live_frame_lock);

    if (notify_now) {
        notify_frame_callback();
    }
}

void apply_range_fft(const uint8_t *data, size_t size)
{
    if (data == nullptr || s_live_frame == nullptr || size < 4 || (size % 4) != 0) {
        return;
    }
    const size_t bins = std::min<size_t>(size / 4, EMOTION_RADAR_RANGE_FFT_BINS);
    if (!s_uart_fft_logged) {
        s_uart_fft_logged = true;
        ESP_LOGI(kTag, "UART 0x0E02 range FFT active: len=%u bins=%u",
                 static_cast<unsigned>(size), static_cast<unsigned>(bins));
    }
    for (size_t k = 0; k < bins; ++k) {
        int16_t iq[2] = {};
        std::memcpy(iq, data + k * 4, sizeof(iq));
        const float mag = std::hypotf(static_cast<float>(iq[0]), static_cast<float>(iq[1]));
        s_fft_scratch[k] = 20.0F * std::log10f(mag + 1.0F);
    }

    const int64_t now_ms = esp_timer_get_time() / 1000;
#if CONFIG_EMOTION_RADAR_PEOPLE_COUNTER
    emotion_radar_counter_on_fft(s_fft_scratch, bins, now_ms);
#endif
    bool notify_now = false;
    portENTER_CRITICAL(&s_live_frame_lock);
    s_live_frame->fft_bin_count = static_cast<uint8_t>(bins);
    std::memcpy(s_live_frame->fft_mag_db, s_fft_scratch, bins * sizeof(float));
    s_live_frame->timestamp_ms = now_ms;
    ++s_live_frame->seq;
    if (s_last_target_frame_ms == 0 || (now_ms - s_last_target_frame_ms) > 200) {
        notify_now = true;
    }
    portEXIT_CRITICAL(&s_live_frame_lock);

    if (notify_now) {
        notify_frame_callback();
    }
}

void apply_targets(const uint8_t *data, size_t size)
{
    int32_t raw_count = 0;
    std::memcpy(&raw_count, data, sizeof(raw_count));
    const size_t compact_size =
        sizeof(raw_count) + static_cast<size_t>(raw_count) * sizeof(target_t);
    const size_t legacy_size =
        sizeof(raw_count) + static_cast<size_t>(raw_count) * sizeof(target_legacy_t);
    const size_t v5_size =
        sizeof(raw_count) + static_cast<size_t>(raw_count) * sizeof(target_v5_t);
    const bool count_valid = raw_count >= 0 && raw_count <= EMOTION_RADAR_MAX_TARGETS;
    size_t target_stride = 0;
    if (count_valid) {
        if (size == v5_size) {
            target_stride = sizeof(target_v5_t);
        } else if (size == legacy_size) {
            target_stride = sizeof(target_legacy_t);
        } else if (size == compact_size) {
            target_stride = sizeof(target_t);
        } else if (size >= v5_size) {
            target_stride = sizeof(target_v5_t);
        } else if (size >= legacy_size) {
            target_stride = sizeof(target_legacy_t);
        } else if (size >= compact_size) {
            target_stride = sizeof(target_t);
        }
    }
    if (!count_valid || target_stride == 0) {
        static TickType_t s_last_invalid_log = 0;
        const TickType_t now = xTaskGetTickCount();
        if (s_last_invalid_log == 0 || now - s_last_invalid_log >= pdMS_TO_TICKS(5000)) {
            s_last_invalid_log = now == 0 ? 1 : now;
            ESP_LOGW(kTag, "invalid target payload: count=%" PRId32 " size=%u", raw_count,
                     static_cast<unsigned>(size));
        }
        return;
    }

    float target_x[EMOTION_RADAR_MAX_TARGETS] = {};
    float target_y[EMOTION_RADAR_MAX_TARGETS] = {};
    float target_z[EMOTION_RADAR_MAX_TARGETS] = {};
    emotion_radar_raw_target_t raw_targets[EMOTION_RADAR_MAX_TARGETS] = {};
    uint8_t raw_target_count = 0;
    bool area_has_target[4] = {};
    uint8_t area_target_count[4] = {};
    const emotion_radar_config_t config = copy_config();
    uint8_t filtered_count = 0;
    for (int32_t index = 0; index < raw_count; ++index) {
        const uint8_t *entry = data + sizeof(raw_count) + static_cast<size_t>(index) * target_stride;
        target_t target = {};
        std::memcpy(&target, entry, sizeof(target));
        if (std::isfinite(target.x) && std::isfinite(target.y) && std::isfinite(target.z) &&
            raw_target_count < EMOTION_RADAR_MAX_TARGETS) {
            raw_targets[raw_target_count].x = target.x;
            raw_targets[raw_target_count].y = target.y;
            raw_targets[raw_target_count].z = target.z;
            if (target_stride == sizeof(target_v5_t)) {
                target_v5_t v5 = {};
                std::memcpy(&v5, entry, sizeof(v5));
                raw_targets[raw_target_count].track_id = v5.track_id;
                raw_targets[raw_target_count].velocity = std::isfinite(v5.aux1) ? v5.aux1 : 0.0F;
            } else {
                raw_targets[raw_target_count].track_id = index;
                raw_targets[raw_target_count].velocity = 0.0F;
            }
            ++raw_target_count;
        }
        if (!target_in_working_volume(target, config)) {
            continue;
        }
        if (filtered_count < EMOTION_RADAR_MAX_TARGETS) {
            target_x[filtered_count] = target.x;
            target_y[filtered_count] = target.y;
            target_z[filtered_count] = target.z;
        }
        const int column_index = static_cast<int>((target.x - kTargetXMin) / 0.6F);
        const int row_index = static_cast<int>((target.y - kTargetYMin) / 0.6F);
        if (column_index >= 0 && column_index <= 10 && row_index >= 0 && row_index <= 10) {
            const size_t column = static_cast<size_t>(column_index >= 10 ? 9 : column_index);
            const size_t row = static_cast<size_t>(row_index >= 10 ? 9 : row_index);
            for (size_t area = 0; area < 4; ++area) {
                if ((config.detect_grids[area][row] & (1U << column)) != 0) {
                    area_has_target[area] = true;
                    if (area_target_count[area] < UINT8_MAX) {
                        ++area_target_count[area];
                    }
                }
            }
        }
        ++filtered_count;
    }

    bool changed = false;
    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&s_state_lock);
    changed = !s_received_valid_frame;
    s_received_valid_frame = true;
    changed |= filtered_count != s_state.target_count;
    changed |= std::memcmp(s_state.area_target_count, area_target_count,
                           sizeof(area_target_count)) != 0;
    s_state.target_count = filtered_count;
    std::memcpy(s_state.target_x, target_x, sizeof(target_x));
    std::memcpy(s_state.target_y, target_y, sizeof(target_y));
    std::memcpy(s_state.target_z, target_z, sizeof(target_z));
    std::memcpy(s_state.area_target_count, area_target_count,
                sizeof(s_state.area_target_count));
    if (filtered_count > 0) {
        s_last_occupied_tick = now == 0 ? 1 : now;
        changed |= !s_pir_detected;
        s_pir_detected = true;
    }
    bool any_area_occupied = false;
    for (size_t area = 0; area < 4; ++area) {
        if (area_has_target[area]) {
            if (s_area_active_tick[area] == 0) {
                s_area_active_tick[area] = now == 0 ? 1 : now;
            }
            const TickType_t active_time = pdMS_TO_TICKS(
                static_cast<uint32_t>(config.active_duration_seconds[area]) * 1000U);
            if (now - s_area_active_tick[area] >= active_time) {
                changed |= !s_state.area_occupied[area];
                s_state.area_occupied[area] = true;
                s_area_last_tick[area] = now == 0 ? 1 : now;
            }
        } else {
            s_area_active_tick[area] = 0;
        }
        any_area_occupied |= s_state.area_occupied[area];
    }
    const bool occupied = s_pir_detected || any_area_occupied;
    changed |= occupied != s_state.occupied;
    s_state.occupied = occupied;
    portEXIT_CRITICAL(&s_state_lock);

    static int32_t last_raw_count = -1;
    static int32_t last_filtered_count = -1;
    if (raw_count != last_raw_count || filtered_count != last_filtered_count) {
        ESP_LOGI(kTag, "targets: raw=%" PRId32 " filtered=%u", raw_count,
                 static_cast<unsigned>(filtered_count));
        last_raw_count = raw_count;
        last_filtered_count = filtered_count;
    }
    if (changed) {
        publish_state();
    }
    if (s_live_frame != nullptr) {
        const int64_t now_ms = esp_timer_get_time() / 1000;
#if CONFIG_EMOTION_RADAR_PEOPLE_COUNTER
        emotion_radar_counter_on_targets(raw_targets, raw_target_count, now_ms);
#endif
        portENTER_CRITICAL(&s_live_frame_lock);
        s_live_frame->raw_target_count = raw_target_count;
        if (raw_target_count > 0) {
            std::memcpy(s_live_frame->raw_targets, raw_targets,
                        static_cast<size_t>(raw_target_count) * sizeof(emotion_radar_raw_target_t));
        }
        s_live_frame->timestamp_ms = now_ms;
        ++s_live_frame->seq;
        s_last_target_frame_ms = now_ms;
        portEXIT_CRITICAL(&s_live_frame_lock);
        notify_frame_callback();
    }
}

void apply_config_response(uint16_t type, const uint8_t *data, size_t size)
{
    emotion_radar_config_t config = copy_config();
    bool changed = false;
    if (type == kNoiseAreaResponseFrame && size >= sizeof(config.noise_area)) {
        std::memcpy(config.noise_area, data, sizeof(config.noise_area));
        if (config.auto_noise_area == 0) {
            config.auto_noise_area = 2;
        } else if (config.auto_noise_area == 1) {
            config.auto_noise_area = 3;
        }
        changed = true;
    } else if (type == kDetectAreaResponseFrame && size >= sizeof(config.detect_area)) {
        std::memcpy(config.detect_area, data, sizeof(config.detect_area));
        changed = true;
    } else if ((type == kSensitivityResponseFrame || type == kTriggerSpeedResponseFrame ||
                type == kInstallModeResponseFrame) && size >= sizeof(int32_t)) {
        int32_t value = 0;
        std::memcpy(&value, data, sizeof(value));
        if (type == kSensitivityResponseFrame && value >= 0 && value <= 2) {
            changed = config.sensitivity != value;
            config.sensitivity = static_cast<uint8_t>(value);
        } else if (type == kTriggerSpeedResponseFrame && value >= 0 && value <= 2) {
            changed = config.trigger_speed != value;
            config.trigger_speed = static_cast<uint8_t>(value);
        } else if (type == kInstallModeResponseFrame && value >= 0 && value <= 1) {
            changed = config.install_mode != value;
            config.install_mode = static_cast<uint8_t>(value);
        }
    } else if (type == kZRangeResponseFrame && size >= sizeof(float) * 2) {
        float range[2] = {};
        std::memcpy(range, data, sizeof(range));
        if (std::isfinite(range[0]) && std::isfinite(range[1]) && range[0] < range[1]) {
            changed = config.z_min != range[0] || config.z_max != range[1];
            config.z_min = range[0];
            config.z_max = range[1];
        }
    }
    if (!changed || !valid_config(config)) {
        return;
    }
    portENTER_CRITICAL(&s_config_lock);
    s_config = config;
    portEXIT_CRITICAL(&s_config_lock);
    const esp_err_t err = persist_config(config);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "failed to persist radar response configuration: %s",
                 esp_err_to_name(err));
    }
}

EventBits_t power_cycle_radar_and_wait_silently(uint32_t timeout_ms)
{
    if (s_version_events == nullptr) {
        return 0;
    }
    gpio_set_level(kPowerGpio, 0);
    vTaskDelay(pdMS_TO_TICKS(1000));
    flush_radar_rx();

    portENTER_CRITICAL(&s_version_lock);
    s_saw_app_frame = false;
    s_last_app_frame_tick = 0;
    s_bootloader_waiting = false;
    s_bootloader_c_count = 0;
    s_bootloader_gap_count = 0;
    s_bootloader_sync_byte = 0;
    s_bootloader_sync_tick = 0;
    s_silent_rx_bytes = 0;
    s_silent_rx_sample_len = 0;
    s_silent_bootloader_probe = true;
    portEXIT_CRITICAL(&s_version_lock);

    xEventGroupClearBits(s_version_events, kBootloaderSyncBit | kAppFrameReceivedBit);
    gpio_set_level(kPowerGpio, 1);

    const EventBits_t bits = xEventGroupWaitBits(
        s_version_events, kBootloaderSyncBit | kAppFrameReceivedBit,
        pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms));
    set_silent_bootloader_probe(false);
    return bits;
}

void config_sync_task(void *)
{
    esp_err_t version_err = ESP_ERR_TIMEOUT;
    if (s_product_upgrade_skipped) {
        vTaskDelay(pdMS_TO_TICKS(700));
        if (bootloader_waiting()) {
            version_err = ESP_ERR_INVALID_STATE;
            ESP_LOGW(kTag, "radar is already in bootloader mode; skipping application version query");
        } else {
            for (unsigned attempt = 1; attempt <= 3; ++attempt) {
                version_err = emotion_radar_request_version(1000);
                if (version_err == ESP_OK || bootloader_waiting()) {
                    break;
                }
                ESP_LOGW(kTag, "radar version query %u/3 failed: %s",
                         attempt, esp_err_to_name(version_err));
                vTaskDelay(pdMS_TO_TICKS(250));
            }
        }
    } else {
        const uint32_t initial_wait_ms =
            kAppBaud != kBootloaderBaud ? kAppProbeWaitMs : kSilentBootloaderWaitMs;
        ESP_LOGI(kTag,
                 "listening silently on radar UART (%d bps) up to %u ms before version query",
                 s_current_baud, static_cast<unsigned>(initial_wait_ms));
        const EventBits_t boot_bits = finish_silent_bootloader_wait(initial_wait_ms);
        if ((boot_bits & kAppFrameReceivedBit) != 0) {
            ESP_LOGI(kTag, "radar application frame received during initial silent listen");
            for (unsigned attempt = 1; attempt <= 3; ++attempt) {
                version_err = emotion_radar_request_version(1000);
                if (version_err == ESP_OK || bootloader_waiting()) {
                    break;
                }
                ESP_LOGW(kTag, "radar version query %u/3 failed: %s",
                         attempt, esp_err_to_name(version_err));
                vTaskDelay(pdMS_TO_TICKS(250));
            }
        } else if ((boot_bits & kBootloaderSyncBit) != 0 || bootloader_waiting()) {
            version_err = ESP_ERR_INVALID_STATE;
            ESP_LOGW(kTag, "radar bootloader detected during silent listen; skipping version query");
        } else if (kAppBaud != kBootloaderBaud) {
            log_silent_probe_summary("initial app-baud silent listen", initial_wait_ms);
            version_err = emotion_radar_request_version(500);
            if (version_err != ESP_OK && !bootloader_waiting() && !application_recently_active(3000)) {
                ESP_LOGI(kTag, "no radar response at %d bps; probing %d bps silently for %u ms",
                         kAppBaud, kBootloaderBaud, static_cast<unsigned>(kSilentBootloaderWaitMs));
                set_radar_baud(kBootloaderBaud);
                begin_silent_bootloader_probe();
                const EventBits_t fallback_bits = finish_silent_bootloader_wait(kSilentBootloaderWaitMs);
                if ((fallback_bits & kAppFrameReceivedBit) != 0) {
                    ESP_LOGI(kTag, "radar application frame received at %d bps", kBootloaderBaud);
                    for (unsigned attempt = 1; attempt <= 3; ++attempt) {
                        version_err = emotion_radar_request_version(1000);
                        if (version_err == ESP_OK || bootloader_waiting()) {
                            break;
                        }
                        ESP_LOGW(kTag, "radar version query %u/3 failed: %s",
                                 attempt, esp_err_to_name(version_err));
                        vTaskDelay(pdMS_TO_TICKS(250));
                    }
                } else if ((fallback_bits & kBootloaderSyncBit) != 0 || bootloader_waiting()) {
                    version_err = ESP_ERR_INVALID_STATE;
                    ESP_LOGW(kTag, "radar bootloader detected at %d bps; skipping version query",
                             kBootloaderBaud);
                } else {
                    log_silent_probe_summary("115200 silent listen", kSilentBootloaderWaitMs);
                    for (unsigned attempt = 1; attempt <= 3; ++attempt) {
                        version_err = emotion_radar_request_version(1000);
                        if (version_err == ESP_OK || bootloader_waiting()) {
                            break;
                        }
                        ESP_LOGW(kTag, "radar version query %u/3 failed: %s",
                                 attempt, esp_err_to_name(version_err));
                        vTaskDelay(pdMS_TO_TICKS(250));
                    }
                    if (version_err != ESP_OK && !bootloader_waiting() &&
                        !application_recently_active(3000)) {
                        ESP_LOGW(kTag,
                                 "radar version queries timed out; power cycling radar and listening silently %u ms",
                                 static_cast<unsigned>(kSilentBootloaderWaitMs));
                        const EventBits_t pc_bits = power_cycle_radar_and_wait_silently(kSilentBootloaderWaitMs);
                        if ((pc_bits & kAppFrameReceivedBit) != 0) {
                            ESP_LOGI(kTag, "radar application frame received after power cycle; re-querying version");
                            version_err = emotion_radar_request_version(1000);
                        } else if ((pc_bits & kBootloaderSyncBit) == 0 && !bootloader_waiting()) {
                            log_silent_probe_summary("post-power-cycle silent listen", kSilentBootloaderWaitMs);
                        }
                    }
                }
            }
        } else {
            log_silent_probe_summary("initial silent listen", kSilentBootloaderWaitMs);
            for (unsigned attempt = 1; attempt <= 3; ++attempt) {
                version_err = emotion_radar_request_version(1000);
                if (version_err == ESP_OK || bootloader_waiting()) {
                    break;
                }
                ESP_LOGW(kTag, "radar version query %u/3 failed: %s",
                         attempt, esp_err_to_name(version_err));
                vTaskDelay(pdMS_TO_TICKS(250));
            }
            if (version_err != ESP_OK && !bootloader_waiting() && !application_recently_active(3000)) {
                ESP_LOGW(kTag,
                         "radar version queries timed out; power cycling radar and listening silently %u ms",
                         static_cast<unsigned>(kSilentBootloaderWaitMs));
                const EventBits_t pc_bits = power_cycle_radar_and_wait_silently(kSilentBootloaderWaitMs);
                if ((pc_bits & kAppFrameReceivedBit) != 0) {
                    ESP_LOGI(kTag, "radar application frame received after power cycle; re-querying version");
                    version_err = emotion_radar_request_version(1000);
                } else if ((pc_bits & kBootloaderSyncBit) == 0 && !bootloader_waiting()) {
                    log_silent_probe_summary("post-power-cycle silent listen", kSilentBootloaderWaitMs);
                }
            }
        }
    }
    bool upgrade_succeeded = false;
#if CONFIG_EMOTION_RADAR_EMBEDDED_FIRMWARE
    const emotion_radar_version_t target = embedded_version();
    radar_upgrade_journal_t journal = {};
    const bool recovery_pending = load_upgrade_journal(&journal) &&
#if !CONFIG_EMOTION_RADAR_IGNORE_PROJECT_MATCH
        journal.project == target.project &&
#endif
        journal.major == target.major &&
        journal.minor == target.minor && journal.patch == target.patch;
    bool should_upgrade = false;
    if (s_product_upgrade_skipped) {
        // V307 skips the upgrade while Uart0Product is set, including a
        // pending recovery. Factory presence checks need the application.
        clear_upgrade_journal();
        ESP_LOGI(kTag, "product mode; radar firmware upgrade skipped");
    } else if (recovery_pending) {
        should_upgrade = true;
        ESP_LOGW(kTag, "radar upgrade recovery is pending (attempts=%u)",
                 static_cast<unsigned>(journal.attempts));
    }
#if CONFIG_EMOTION_RADAR_AUTO_UPGRADE
    if (!s_product_upgrade_skipped && !should_upgrade && version_err == ESP_OK) {
        const emotion_radar_version_t current = copy_version();
        if (same_version(current, target)) {
            clear_upgrade_journal();
            ESP_LOGI(kTag, "radar firmware %u.%u.%u.%u matches embedded %u.%u.%u.%u",
                     static_cast<unsigned>(current.project), static_cast<unsigned>(current.major),
                     static_cast<unsigned>(current.minor), static_cast<unsigned>(current.patch),
                     static_cast<unsigned>(target.project), static_cast<unsigned>(target.major),
                     static_cast<unsigned>(target.minor), static_cast<unsigned>(target.patch));
        } else {
            ESP_LOGI(kTag,
                     "radar firmware differs and will be updated: installed=%u.%u.%u.%u embedded=%u.%u.%u.%u",
                     static_cast<unsigned>(current.project), static_cast<unsigned>(current.major),
                     static_cast<unsigned>(current.minor), static_cast<unsigned>(current.patch),
                     static_cast<unsigned>(target.project), static_cast<unsigned>(target.major),
                     static_cast<unsigned>(target.minor), static_cast<unsigned>(target.patch));
            should_upgrade = true;
        }
    }
#endif
    // Match dna_esp32: a live XMODEM 'C' means the radar is already in its
    // bootloader. Send the embedded image even when no NVS journal exists and
    // even when the application version could not be queried.
    if (!should_upgrade && bootloader_waiting()) {
        ESP_LOGW(kTag, "radar bootloader is requesting firmware; starting embedded image recovery");
        should_upgrade = true;
    }
    if (should_upgrade) {
        const esp_err_t upgrade_err = emotion_radar_upgrade_embedded_firmware();
        if (upgrade_err == ESP_OK) {
            upgrade_succeeded = true;
            version_err = ESP_OK;
        } else {
            ESP_LOGE(kTag, "radar firmware upgrade/recovery failed: %s",
                     esp_err_to_name(upgrade_err));
        }
    }
#else
    if (bootloader_waiting()) {
        ESP_LOGW(kTag, "radar bootloader is requesting firmware, but no image is embedded");
    }
#endif
    if (bootloader_waiting()) {
        ESP_LOGW(kTag, "radar remains in bootloader mode; saved configuration sync skipped");
    } else if (s_product_upgrade_skipped) {
        /* V307 AndarProductCheck reads the radar's own presence output and
           does not push host defaults first. Sensitivity, install mode and
           the Z range can filter a person at the fixture down to all zeros. */
        ESP_LOGI(kTag, "product mode; radar configuration sync skipped");
    } else if (version_err != ESP_OK && !upgrade_succeeded && !application_recently_active(30000)) {
        ESP_LOGW(kTag, "radar unresponsive (no version/app frame and no bootloader 'C'/NAK); saved configuration sync skipped");
    } else if (!radar_supports_host_config()) {
        ESP_LOGI(kTag, "radar project 5 does not support host config commands; UART config sync skipped");
    } else {
        const emotion_radar_config_t config = copy_config();
        const esp_err_t err = send_config_to_radar(config, nullptr);
        if (err == ESP_OK) {
            ESP_LOGI(kTag, "saved radar configuration commands transmitted over UART");
        } else {
            ESP_LOGW(kTag, "failed to synchronize saved radar configuration: %s",
                     esp_err_to_name(err));
        }
#if EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD
        const esp_err_t spi_err = emotion_radar_spi_start(send_point_cloud_enable);
        if (spi_err == ESP_OK) {
            const esp_err_t pc_err = send_point_cloud_enable();
            if (pc_err != ESP_OK) {
                ESP_LOGW(kTag, "failed to enable radar SPI point cloud: %s",
                         esp_err_to_name(pc_err));
            }
        } else {
            ESP_LOGE(kTag, "failed to start radar SPI point-cloud receiver: %s",
                     esp_err_to_name(spi_err));
        }
#endif
    }
    vTaskDelete(nullptr);
}

void radar_task(void *)
{
    uint8_t *frame = s_frame_buffer;
    uint8_t header_bytes[sizeof(wire_header_t)] = {};
    size_t header_size = 0;
    while (true) {
        if (upgrade_flag()) {
            header_size = 0;
            xEventGroupSetBits(s_version_events, kReaderPausedBit);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        xEventGroupClearBits(s_version_events, kReaderPausedBit);
        expire_occupancy_if_needed();
        uint8_t byte = 0;
        if (!read_uart_byte(&byte, pdMS_TO_TICKS(500))) {
            header_size = 0;
            continue;
        }
        record_silent_rx_byte(byte);
        if (header_size == 0 && byte != 0x01) {
            if (silent_bootloader_probe() && !application_recently_active(2000)) {
                if (byte == 'C') {
                    mark_bootloader_sync_byte(byte);
                    ESP_LOGW(kTag,
                             "radar bootloader XMODEM request detected during silent listen (0x%02x)",
                             static_cast<unsigned>(byte));
                }
            } else if (byte == 'C') {
                // dna_esp32 only treats 'C' as bootloader when the application is
                // not producing Andar frames. A lone 0x43 between occupancy/version
                // frames is not enough to skip the 0x3000 upgrade command.
                if (!application_recently_active(1000) && note_bootloader_request_byte()) {
                    ESP_LOGW(kTag, "radar bootloader XMODEM request detected");
                }
            } else {
                note_bootloader_gap_byte();
            }
            continue;
        }
        header_bytes[header_size++] = byte;
        if (header_size < sizeof(header_bytes)) {
            continue;
        }
        wire_header_t wire = {};
        std::memcpy(&wire, header_bytes, sizeof(wire));
        const uint16_t len = read_be16(wire.len);
        const uint16_t type = read_be16(wire.type);
        if (wire.sof != 0x01 || checksum(reinterpret_cast<uint8_t *>(&wire), sizeof(wire) - 1) !=
                                  wire.header_checksum || len + 1 > kFrameBufferSize) {
            size_t next = 1;
            while (next < header_size && header_bytes[next] != 0x01) {
                ++next;
            }
            if (next < header_size) {
                header_size -= next;
                std::memmove(header_bytes, header_bytes + next, header_size);
            } else {
                header_size = 0;
            }
            continue;
        }
        header_size = 0;
        // Andar frames with LEN == 0 contain only the header.  In particular,
        // the radar's 0xFFFF request acknowledgement has no body checksum;
        // treating the next frame's SOF as a checksum would desynchronize the
        // stream and make every subsequent response fail validation.
        if (len > 0) {
            if (!read_exact(frame, len + 1, pdMS_TO_TICKS(500))) {
                ESP_LOGW(kTag, "incomplete radar frame: id=0x%04x type=0x%04x len=%u",
                         static_cast<unsigned>(read_be16(wire.id)),
                         static_cast<unsigned>(type), static_cast<unsigned>(len));
                continue;
            }
            const uint8_t xor_inverted = checksum(frame, len);
            if (xor_inverted != frame[len]) {
                uint8_t sum = 0;
                for (size_t index = 0; index < len; ++index) {
                    sum = static_cast<uint8_t>(sum + frame[index]);
                }
                ESP_LOGW(kTag,
                         "invalid frame checksum: id=0x%04x type=0x%04x len=%u "
                         "received=0x%02x xor_inv=0x%02x xor=0x%02x "
                         "sum=0x%02x sum_inv=0x%02x",
                         static_cast<unsigned>(read_be16(wire.id)),
                         static_cast<unsigned>(type), static_cast<unsigned>(len),
                         static_cast<unsigned>(frame[len]),
                         static_cast<unsigned>(xor_inverted),
                         static_cast<unsigned>(static_cast<uint8_t>(~xor_inverted)),
                         static_cast<unsigned>(sum),
                         static_cast<unsigned>(static_cast<uint8_t>(~sum)));
                ESP_LOG_BUFFER_HEX_LEVEL(kTag, header_bytes, sizeof(header_bytes), ESP_LOG_WARN);
                ESP_LOG_BUFFER_HEX_LEVEL(kTag, frame, std::min<size_t>(len + 1, 64), ESP_LOG_WARN);
                continue;
            }
        }
        note_application_frame();
        if (type == kFirmwareVersionFrame || type == kStartupVersionFrame) {
            radar_version_payload_t version = {};
            if (parse_version_payload(type, frame, len, &version)) {
                set_version(version, type == kFirmwareVersionFrame);
            } else if (!(type == kStartupVersionFrame && len > 32) &&
                       !(type == kFirmwareVersionFrame && len == 0)) {
                ESP_LOGW(kTag, "invalid radar version payload: type=0x%04x len=%u",
                         static_cast<unsigned>(type), static_cast<unsigned>(len));
            }
        } else if (type == kPresenceFrame && len >= sizeof(presence_frame_t)) {
            apply_presence(reinterpret_cast<const presence_frame_t *>(frame));
        } else if (type == kTargetFrame && len >= sizeof(int32_t)) {
            apply_targets(frame, len);
        } else if (type == kPointCloudFrame && len >= sizeof(uint32_t)) {
            apply_point_cloud(frame, len);
        } else if (type == kRangeFftFrame && len >= 4) {
            apply_range_fft(frame, len);
        } else if (type == kNoiseAreaResponseFrame || type == kDetectAreaResponseFrame ||
                   type == kSensitivityResponseFrame || type == kTriggerSpeedResponseFrame ||
                   type == kZRangeResponseFrame || type == kInstallModeResponseFrame) {
            if (radar_supports_host_config()) {
                apply_config_response(type, frame, len);
            }
        }
        emotion_radar_raw_frame_cb_t raw_cb = nullptr;
        void *raw_ctx = nullptr;
        portENTER_CRITICAL(&s_raw_frame_cb_lock);
        raw_cb = s_raw_frame_cb;
        raw_ctx = s_raw_frame_cb_ctx;
        portEXIT_CRITICAL(&s_raw_frame_cb_lock);
        if (raw_cb != nullptr) {
            raw_cb(type, frame, len, raw_ctx);
        }
    }
}
}

extern "C" esp_err_t emotion_radar_start_ex(bool skip_upgrade)
{
    if (s_task != nullptr) {
        return ESP_OK;
    }
    s_product_upgrade_skipped = skip_upgrade;
    load_config();
    load_version_cache();
#if CONFIG_EMOTION_RADAR_PEOPLE_COUNTER
    emotion_radar_counter_init();
#endif
    if (s_tx_mutex == nullptr) {
        s_tx_mutex = xSemaphoreCreateMutex();
        if (s_tx_mutex == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_operation_mutex == nullptr) {
        s_operation_mutex = xSemaphoreCreateMutex();
        if (s_operation_mutex == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_version_events == nullptr) {
        s_version_events = xEventGroupCreate();
        if (s_version_events == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }
    gpio_config_t power = {};
    power.pin_bit_mask = 1ULL << kPowerGpio;
    power.mode = GPIO_MODE_OUTPUT;
    power.pull_up_en = GPIO_PULLUP_DISABLE;
    power.pull_down_en = GPIO_PULLDOWN_DISABLE;
    power.intr_type = GPIO_INTR_DISABLE;
    esp_err_t err = gpio_config(&power);
    if (err != ESP_OK) {
        return err;
    }

    uart_config_t config = {};
    config.baud_rate = CONFIG_EMOTION_RADAR_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    err = uart_driver_install(static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART),
                              kDriverRxBufferSize, 0, 0, nullptr, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    ESP_ERROR_CHECK(uart_param_config(static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART), &config));
    ESP_ERROR_CHECK(uart_set_pin(static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART),
                                 kTxGpio, kRxGpio,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    if (s_frame_buffer == nullptr) {
        s_frame_buffer = static_cast<uint8_t *>(heap_caps_calloc(
            kFrameBufferSize, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (s_frame_buffer == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_live_frame == nullptr) {
        s_live_frame = static_cast<emotion_radar_live_frame_t *>(heap_caps_calloc(
            1, sizeof(emotion_radar_live_frame_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (s_live_frame == nullptr) {
            s_live_frame = static_cast<emotion_radar_live_frame_t *>(heap_caps_calloc(
                1, sizeof(emotion_radar_live_frame_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
        if (s_live_frame == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_parsed_points == nullptr) {
        s_parsed_points = static_cast<emotion_radar_cloud_point_t *>(heap_caps_calloc(
            EMOTION_RADAR_MAX_POINTS, sizeof(emotion_radar_cloud_point_t),
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (s_parsed_points == nullptr) {
            s_parsed_points = static_cast<emotion_radar_cloud_point_t *>(heap_caps_calloc(
                EMOTION_RADAR_MAX_POINTS, sizeof(emotion_radar_cloud_point_t),
                MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
        if (s_parsed_points == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_rx_ring == nullptr) {
        psram_ringbuf_config_t ring_config = psram_ringbuf_default_config(kRxRingSize);
        s_rx_ring = psram_ringbuf_create(&ring_config);
        if (s_rx_ring == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (!s_product_upgrade_skipped) {
        begin_silent_bootloader_probe();
    }
    gpio_set_level(kPowerGpio, 1);
    s_current_baud = CONFIG_EMOTION_RADAR_BAUD;
    if (xTaskCreate(radar_task, "emotion_radar", CONFIG_EMOTION_RADAR_TASK_STACK_SIZE,
                    nullptr, 3, &s_task) != pdPASS) {
        s_task = nullptr;
        set_silent_bootloader_probe(false);
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(config_sync_task, "radar_cfg_sync", 4096, nullptr, 3, nullptr) != pdPASS) {
        set_silent_bootloader_probe(false);
        ESP_LOGW(kTag, "failed to create radar configuration sync task");
    }
    ESP_LOGI(kTag, "radar ready: UART%d baud=%d TX=%d RX=%d power=%d",
             CONFIG_EMOTION_RADAR_UART, s_current_baud, kTxGpio, kRxGpio, kPowerGpio);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_start(void)
{
    return emotion_radar_start_ex(false);
}

extern "C" esp_err_t emotion_radar_request_version(uint32_t timeout_ms)
{
    if (s_task == nullptr || s_operation_mutex == nullptr || s_version_events == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (timeout_ms == 0) {
        timeout_ms = 1000;
    }
    xSemaphoreTake(s_operation_mutex, portMAX_DELAY);
    if (upgrade_flag() || bootloader_waiting()) {
        xSemaphoreGive(s_operation_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    const esp_err_t err = request_version_locked(timeout_ms);
    xSemaphoreGive(s_operation_mutex);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "radar version query failed: %s", esp_err_to_name(err));
    }
    return err;
}

extern "C" esp_err_t emotion_radar_get_version(emotion_radar_version_t *version)
{
    if (version == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    bool observed = false;
    portENTER_CRITICAL(&s_version_lock);
    *version = s_version;
    observed = s_version_observed;
    portEXIT_CRITICAL(&s_version_lock);
    if (!version->valid || !observed) {
        *version = {};
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

extern "C" bool emotion_radar_upgrade_in_progress(void)
{
    return upgrade_flag();
}

esp_err_t upgrade_firmware_locked(const uint8_t *firmware, size_t firmware_size,
                                  const emotion_radar_version_t &expected)
{
    if (s_task == nullptr || firmware == nullptr || firmware_size == 0 || !expected.valid) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xTaskGetCurrentTaskHandle() == s_task) {
        ESP_LOGE(kTag, "radar upgrade cannot be started from the radar parser task");
        return ESP_ERR_INVALID_STATE;
    }

    emotion_radar_version_t current = copy_version();
    bool recovering_bootloader = bootloader_waiting();
    if (!recovering_bootloader) {
        const esp_err_t query_err = request_version_locked(1500);
        current = copy_version();
        if (query_err != ESP_OK) {
            // The version query can time out because the radar entered the
            // bootloader while we were asking. dna_esp32 treats a live 'C' as
            // enough authorization to send the image.
            recovering_bootloader = bootloader_waiting();
            if (!recovering_bootloader) {
                return query_err;
            }
            ESP_LOGW(kTag, "radar version query failed (%s); resuming bootloader recovery",
                     esp_err_to_name(query_err));
        }
    }
    if (!recovering_bootloader && current.valid && same_version(current, expected)) {
        ESP_LOGI(kTag, "radar firmware already at requested version %u.%u.%u.%u",
                 static_cast<unsigned>(expected.project), static_cast<unsigned>(expected.major),
                 static_cast<unsigned>(expected.minor), static_cast<unsigned>(expected.patch));
        clear_upgrade_journal();
        return ESP_OK;
    }

    const esp_err_t journal_err = record_upgrade_attempt(expected);
    if (journal_err != ESP_OK) {
        return journal_err;
    }
    log_version("radar upgrade target:", expected);
    ESP_LOGI(kTag, "starting radar firmware upgrade (%u bytes)", static_cast<unsigned>(firmware_size));

    set_upgrade_flag(true);
    xEventGroupClearBits(s_version_events, kReaderPausedBit);
    const EventBits_t pause_bits = xEventGroupWaitBits(s_version_events, kReaderPausedBit,
                                                        pdFALSE, pdFALSE,
                                                        pdMS_TO_TICKS(1500));
    if ((pause_bits & kReaderPausedBit) == 0) {
        set_upgrade_flag(false);
        ESP_LOGE(kTag, "radar UART parser did not pause for firmware upgrade");
        return ESP_ERR_TIMEOUT;
    }
    // Live Andar frames mean the application is still running. dna_esp32 always
    // sends 0x3000 in that case, even if a stray 'C' was seen on the UART.
    const bool entered_bootloader = bootloader_waiting() && !application_recently_active(2000);
    esp_err_t result = ESP_OK;
    if (!entered_bootloader) {
        xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
        result = send_frame_unlocked(kFirmwareUpgradeFrame, nullptr, 0);
        xSemaphoreGive(s_tx_mutex);
        if (result == ESP_OK) {
            // From this point onward, only a successfully parsed application
            // frame proves that the radar has left the bootloader.
            ESP_LOGI(kTag, "radar bootloader request sent (baud=%d)", s_current_baud);
            vTaskDelay(pdMS_TO_TICKS(150));
            if (s_current_baud != kBootloaderBaud) {
                set_radar_baud(kBootloaderBaud);
            } else {
                flush_radar_rx();
            }
            set_bootloader_waiting(false);
            set_bootloader_waiting(true);
        }
    } else {
        ESP_LOGW(kTag, "resuming transfer to radar bootloader without sending 0x3000");
        if (s_current_baud != kBootloaderBaud) {
            set_radar_baud(kBootloaderBaud);
        }
    }
    if (result == ESP_OK) {
        result = xmodem_transmit(firmware, firmware_size);
    }
    if (result == ESP_OK) {
        ESP_LOGI(kTag, "radar XMODEM transfer acknowledged; power cycling radar");
        // V307 RadarPower(false/true): the radar does not leave its bootloader
        // after XMODEM ACK unless its supply is removed.
        gpio_set_level(kPowerGpio, 0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        uart_flush_input(static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART));
        if (s_rx_ring != nullptr) {
            psram_ringbuf_clear(s_rx_ring);
        }
        if (s_current_baud != kAppBaud) {
            set_radar_baud(kAppBaud);
        }
        gpio_set_level(kPowerGpio, 1);
        vTaskDelay(pdMS_TO_TICKS(2000));
    } else {
        ESP_LOGE(kTag, "radar firmware transfer failed: %s", esp_err_to_name(result));
        // Give a late bootloader 'C' time to land in the ring while the parser
        // is still paused, so the next boot's recovery can see it.
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    set_upgrade_flag(false);
    set_bootloader_waiting(false);
    if (result != ESP_OK) {
        return result;
    }
    uart_flush_input(static_cast<uart_port_t>(CONFIG_EMOTION_RADAR_UART));
    if (s_rx_ring != nullptr) {
        psram_ringbuf_clear(s_rx_ring);
    }

    // V307 retries TYPE_FIRMWARE_VERSION for up to 15 seconds and ignores
    // the 0x0100 startup string. One 3-second wait loses that response.
    result = ESP_ERR_TIMEOUT;
    const TickType_t verify_start = xTaskGetTickCount();
    for (unsigned attempt = 1; xTaskGetTickCount() - verify_start < pdMS_TO_TICKS(15000);
         ++attempt) {
        result = request_version_locked(500);
        if (result == ESP_OK) {
            break;
        }
        ESP_LOGW(kTag, "radar reboot version query %u failed: %s",
                 attempt, esp_err_to_name(result));
    }
    if (result != ESP_OK) {
        ESP_LOGE(kTag, "radar reboot version verification failed: %s", esp_err_to_name(result));
        return result;
    }
    current = copy_version();
    if (!current.valid || !same_version(current, expected)) {
        ESP_LOGE(kTag,
                 "radar version verification mismatch: got=%u.%u.%u.%u expected=%u.%u.%u.%u",
                 static_cast<unsigned>(current.project), static_cast<unsigned>(current.major),
                 static_cast<unsigned>(current.minor), static_cast<unsigned>(current.patch),
                 static_cast<unsigned>(expected.project), static_cast<unsigned>(expected.major),
                 static_cast<unsigned>(expected.minor), static_cast<unsigned>(expected.patch));
        return ESP_ERR_INVALID_VERSION;
    }
    clear_upgrade_journal();
    ESP_LOGI(kTag, "radar firmware upgrade verified successfully");
#if EMOTION_RADAR_ENABLE_SPI_POINT_CLOUD
    if (!s_product_upgrade_skipped) {
        (void)send_point_cloud_enable();
    }
#endif
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_upgrade_firmware(
    const uint8_t *firmware, size_t firmware_size,
    const emotion_radar_version_t *expected_version)
{
    if (firmware == nullptr || firmware_size == 0 || expected_version == nullptr ||
        !expected_version->valid) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_operation_mutex == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_operation_mutex, portMAX_DELAY);
    const esp_err_t err = upgrade_firmware_locked(firmware, firmware_size, *expected_version);
    xSemaphoreGive(s_operation_mutex);
    return err;
}

extern "C" esp_err_t emotion_radar_upgrade_embedded_firmware(void)
{
#if CONFIG_EMOTION_RADAR_EMBEDDED_FIRMWARE
    const uintptr_t begin = reinterpret_cast<uintptr_t>(radar_firmware_start);
    const uintptr_t end = reinterpret_cast<uintptr_t>(radar_firmware_end);
    if (end <= begin) {
        return ESP_ERR_NOT_FOUND;
    }
    const emotion_radar_version_t expected = embedded_version();
    return emotion_radar_upgrade_firmware(radar_firmware_start,
                                          static_cast<size_t>(end - begin), &expected);
#else
    ESP_LOGW(kTag, "embedded radar firmware is disabled; enable CONFIG_EMOTION_RADAR_EMBEDDED_FIRMWARE");
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

extern "C" esp_err_t emotion_radar_get_state(emotion_radar_state_t *state)
{
    if (state == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_state_lock);
    *state = s_state;
    portEXIT_CRITICAL(&s_state_lock);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_get_config(emotion_radar_config_t *config)
{
    if (config == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    *config = copy_config();
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_apply_config(const emotion_radar_config_t *config)
{
    if (config == nullptr || !valid_config(*config)) {
        return ESP_ERR_INVALID_ARG;
    }
    const emotion_radar_config_t previous = copy_config();
    if (std::memcmp(&previous, config, sizeof(previous)) == 0) {
        return ESP_OK;
    }

    esp_err_t err = persist_config(*config);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "failed to persist radar configuration: %s", esp_err_to_name(err));
        return err;
    }
    portENTER_CRITICAL(&s_config_lock);
    s_config = *config;
    portEXIT_CRITICAL(&s_config_lock);

    if (std::memcmp(previous.detect_grids, config->detect_grids,
                    sizeof(previous.detect_grids)) != 0) {
        portENTER_CRITICAL(&s_state_lock);
        std::memset(s_state.area_occupied, 0, sizeof(s_state.area_occupied));
        std::memset(s_state.area_target_count, 0, sizeof(s_state.area_target_count));
        std::memset(s_area_active_tick, 0, sizeof(s_area_active_tick));
        std::memset(s_area_last_tick, 0, sizeof(s_area_last_tick));
        s_state.occupied = s_pir_detected;
        portEXIT_CRITICAL(&s_state_lock);
        publish_state();
    }

    if (!radar_supports_host_config()) {
        ESP_LOGI(kTag, "radar configuration saved to NVS (UART config skipped for project 5)");
        return ESP_OK;
    }

    err = send_config_to_radar(*config, &previous);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "radar configuration saved but UART apply failed: %s",
                 esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(kTag, "radar configuration saved and applied");
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_reset_presence(void)
{
    if (radar_supports_host_config()) {
        const esp_err_t err = send_control(kSetNoPresence);
        if (err != ESP_OK) {
            return err;
        }
    }
    portENTER_CRITICAL(&s_state_lock);
    s_pir_detected = false;
    s_state.occupied = false;
    s_state.target_count = 0;
    std::memset(s_state.area_occupied, 0, sizeof(s_state.area_occupied));
    std::memset(s_state.area_target_count, 0, sizeof(s_state.area_target_count));
    std::memset(s_area_active_tick, 0, sizeof(s_area_active_tick));
    std::memset(s_area_last_tick, 0, sizeof(s_area_last_tick));
    portEXIT_CRITICAL(&s_state_lock);
    publish_state();
    return ESP_OK;
}


extern "C" bool emotion_radar_product_check(uint32_t timeout_ms, char *reason, size_t reason_len)
{
    if (timeout_ms == 0) {
        timeout_ms = 15000;
    }
    if (reason != nullptr && reason_len > 0) {
        reason[0] = '\0';
    }

    /* V307 AndarProductCheck retries TYPE_FIRMWARE_VERSION with a 500 ms
       read until one valid payload arrives. One 1000 ms query is not enough
       while the radar is still leaving its boot banner. */
    emotion_radar_version_t version = {};
    esp_err_t version_err = ESP_ERR_TIMEOUT;
    const TickType_t version_deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (xTaskGetTickCount() < version_deadline) {
        version_err = emotion_radar_request_version(500);
        if (version_err == ESP_OK) {
            version_err = emotion_radar_get_version(&version);
            if (version_err == ESP_OK && version.valid) break;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (version_err != ESP_OK || !version.valid) {
        if (reason != nullptr && reason_len > 0) {
            snprintf(reason, reason_len, "radar version fail");
        }
        ESP_LOGE(kTag, "product radar version fail: %s", esp_err_to_name(version_err));
        return false;
    }

    ESP_LOGI(kTag, "product radar version ready: project %u, %u.%u.%u",
             static_cast<unsigned>(version.project), static_cast<unsigned>(version.major),
             static_cast<unsigned>(version.minor), static_cast<unsigned>(version.patch));

    /* Version is ready. Keep watching raw 0x0A0A for 15 seconds. V307 stopped
       after 10 frames (about one second when the radar is already streaming),
       which is shorter than the module's startup/occupancy delay. Pass on any
       nonzero area. area_occupied is filtered by detect_grids and stays empty
       with the factory default, so it must not be used here. */
    bool last_is[4] = {};
    uint32_t seen_seq = 0;
    int presence_frames = 0;
    const TickType_t presence_deadline = xTaskGetTickCount() + pdMS_TO_TICKS(15000);
    while (xTaskGetTickCount() < presence_deadline) {
        bool raw_presence[4] = {};
        uint32_t seq = 0;
        copy_raw_presence(raw_presence, &seq);
        if (seq != seen_seq) {
            seen_seq = seq;
            presence_frames++;
            for (int i = 0; i < 4; ++i) last_is[i] = raw_presence[i];
            if (raw_presence[0] || raw_presence[1] || raw_presence[2] || raw_presence[3]) {
                ESP_LOGI(kTag, "andar version(project %u):%u.%u.%u",
                         static_cast<unsigned>(version.project), static_cast<unsigned>(version.major),
                         static_cast<unsigned>(version.minor), static_cast<unsigned>(version.patch));
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    ESP_LOGE(kTag, "product radar presence fail, frames:%d last:%d,%d,%d,%d",
             presence_frames, last_is[0], last_is[1], last_is[2], last_is[3]);
    if (reason != nullptr && reason_len > 0) {
        snprintf(reason, reason_len, "radar presence fail: frames=%d last=%d,%d,%d,%d",
                 presence_frames, last_is[0], last_is[1], last_is[2], last_is[3]);
    }
    return false;
}

extern "C" bool emotion_radar_is_present(void)
{
    bool present;
    portENTER_CRITICAL(&s_state_lock);
    present = s_received_valid_frame;
    portEXIT_CRITICAL(&s_state_lock);
    return present;
}

extern "C" esp_err_t emotion_radar_register_point_cloud_callback(
    emotion_radar_point_cloud_cb_t cb, void *user_ctx)
{
    return emotion_radar_spi_register_callback(cb, user_ctx);
}

extern "C" esp_err_t emotion_radar_get_live_frame(emotion_radar_live_frame_t *out)
{
    if (out == nullptr || s_live_frame == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    portENTER_CRITICAL(&s_live_frame_lock);
    std::memcpy(out, s_live_frame, sizeof(*out));
    portEXIT_CRITICAL(&s_live_frame_lock);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_register_frame_callback(
    emotion_radar_frame_cb_t cb, void *user_ctx)
{
    portENTER_CRITICAL(&s_live_frame_lock);
    s_frame_cb = cb;
    s_frame_cb_ctx = user_ctx;
    portEXIT_CRITICAL(&s_live_frame_lock);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_register_raw_frame_callback(
    emotion_radar_raw_frame_cb_t cb, void *user_ctx)
{
    portENTER_CRITICAL(&s_raw_frame_cb_lock);
    s_raw_frame_cb = cb;
    s_raw_frame_cb_ctx = (cb != nullptr) ? user_ctx : nullptr;
    portEXIT_CRITICAL(&s_raw_frame_cb_lock);
    return ESP_OK;
}
