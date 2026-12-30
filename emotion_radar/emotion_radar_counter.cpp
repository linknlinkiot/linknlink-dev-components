#include "emotion_radar_counter.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <inttypes.h>

#include <esp_attr.h>
#include <esp_log.h>
#include <esp_rom_crc.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "emotion_nvs.h"

namespace {

constexpr char kTag[] = "emotion_radar_cnt";

constexpr uint32_t kCfgMagic = 0x52434347;   // "RCCG"
constexpr uint32_t kValMagic = 0x52434E54;   // "RCNT"
constexpr uint32_t kRtcMagic = 0x5254434E;   // "RTCN"
constexpr uint32_t kRoiMagic = 0x5243524F;   // "RCRO"
constexpr uint16_t kRoiRowMask = 0x03FFU;

constexpr int64_t kNvsQuietFlushMs = 10000;
constexpr int64_t kNvsMaxDirtyMs = 60000;

constexpr int64_t kTrackExpireMs = 900;
constexpr int64_t kClutterExpireMs = 300;
constexpr int64_t kCountCooldownMs = 1500;
constexpr int64_t kFftPulseWindowMs = 2000;
constexpr size_t kFftHistorySize = 48;
constexpr size_t kFftMinBin = 2;
constexpr size_t kFftMaxBin = 48;
constexpr size_t kShadowMinBin = 48;
constexpr size_t kShadowSearchMinBin = 44;
constexpr float kShadowBgThresholdDb = 55.0F;
constexpr float kShadowStrongFloorPeakDb = 73.5F;
constexpr float kShadowWeakMinBgDb = 45.0F;
constexpr float kShadowWeakPeakDropDb = 20.0F;
constexpr size_t kShadowMinBins = 3;
constexpr int64_t kCrossReachWinMs = 1400;
constexpr float kCrossMinDestReachM = 0.55F;
constexpr float kCrossMinDepartDistM = 0.80F;
constexpr float kCrossMinSpanM = 1.60F;
constexpr size_t kStaticDeltaMinBin = 40;
constexpr float kStaticFrameDeltaMaxDb = 2.5F;
constexpr float kStaticBodyFrameDeltaMaxDb = 3.5F;
constexpr int64_t kBgForceRelearnQuietMs = 1500;
constexpr size_t kBodyMinBin = 16;
constexpr size_t kBodyMaxBin = 29;
constexpr float kBodyActiveGainDb = 5.0F;
constexpr float kBodyMinAreaDbS = 17.5F;
constexpr int64_t kBodyMinDurMs = 1450;
constexpr float kBodyAreaPerPersonDbS = 11.5F;
constexpr size_t kBodyNearMinBin = 4;
constexpr size_t kBodyNearMaxBin = 16;  // bins 4..15
constexpr float kBodyNearActiveDb = 5.0F;
constexpr size_t kBodyNearMinFrames = 3;
constexpr float kBodyNearMinPeakDb = 6.0F;
constexpr size_t kDoorLeafMinBin = 8;
constexpr size_t kDoorLeafMaxBin = 19;  // bins 8..18
constexpr float kDoorLeafBgMinDb = 45.0F;
constexpr size_t kDoorLeafMinBins = 3;
constexpr float kDoorLeafDropDb = 8.0F;
constexpr float kDoorLeafRiseDb = 10.0F;
constexpr int64_t kDoorModeHoldMs = 2500;
constexpr int64_t kDoorAbortRecentPulseMs = 1000;
constexpr size_t kDoorBodyMinBin = 18;
constexpr size_t kDoorBodyMaxBin = 28;  // bins 18..27
constexpr float kDoorBodyBidirMinRatio = 0.30F;
constexpr size_t kDoorBodyBidirMinPostFrames = 4;
constexpr float kDoorBodyMultiMinAreaDbS = 20.0F;
constexpr float kDoorBodyMultiMinPeakDb = 15.0F;
constexpr size_t kPendingPulseMax = 12;
constexpr size_t kPulseSampleMax = 160;
constexpr float kBodyPrimaryMaxFloorPeakDb = 68.0F;
constexpr size_t kBodyPrimMinBin = 16;
constexpr size_t kBodyPrimMaxBin = 28;   // bins 16..27 (1.6 m .. 2.7 m reference torso band)
constexpr size_t kBodyPrimBandBins = kBodyPrimMaxBin - kBodyPrimMinBin;
constexpr size_t kBodyPrimRefFloorLowBin = 48;
constexpr size_t kBodyPrimRefFloorHighBin = 50;
constexpr size_t kBodyPrimMinAdaptBin = 12;
constexpr size_t kBodyPrimMaxAdaptBin = 28;
constexpr float kBodyPrimRefCenterBin = 21.5F;
constexpr float kBodyPrimRangeLossDb = 22.0F;
constexpr float kBodyPrimOnDb = 5.0F;
constexpr float kBodyPrimOffDb = 3.2F;
constexpr float kBodyPrimPeakMinDb = 7.0F;
constexpr float kBodyPrimMinAreaDbS = 3.5F;
constexpr int64_t kBodyPrimMinDurMs = 450;
constexpr size_t kBodyPrimMinFramesOn = 4;
constexpr int64_t kBodyPrimPostWinMs = 1500;
constexpr float kBodyPrimExcessFloorDb = 3.0F;
constexpr float kBodyPrimExcessCapDb = 10.0F;
constexpr float kBodyPrimLinFloorDb = 36.0F;
constexpr float kBodyPrimLinBinCapDb = 16.0F;
constexpr float kBodyPrimShadowWeight = 0.20F;
constexpr float kBodyPrimAreaOffsetDbS = 0.80F;
constexpr float kBodyPrimAreaPerPersonDbS = 3.70F;
constexpr float kBodyPrimSpeedRefMps = 0.60F;
constexpr float kBodyPrimSpeedMinMps = 0.45F;
constexpr float kBodyPrimSpeedMaxMps = 0.72F;
constexpr float kBodyPrimSpeedExp = 0.85F;
constexpr uint8_t kBodyPrimMaxPeople = 6;
constexpr float kBodyPrimBidirMinRatio = 0.25F;
constexpr float kBodyPrimBidirFourQuadMinRatio = 0.18F;
constexpr int64_t kBodyPrimBidirPreWinMs = 2500;
constexpr int64_t kBodyPrimBidirPostWinMs = 1500;
constexpr int64_t kBodyPrimNearDispPostMs = 400;
constexpr float kBodyPrimCrossMinOrigM = 0.50F;
constexpr float kBodyPrimCrossMinDestM = 0.60F;
constexpr float kBodyPrimCrossMinSpanM = 1.60F;
constexpr int64_t kBodyPrimDispWinMs = 1500;
constexpr float kBodyPrimSideTurnMinDzM = 1.50F;
constexpr float kBodyPrimSideTurnMinDxM = 0.60F;
constexpr float kBodyPrimSideTurnMaxXv = 0.25F;
constexpr float kBodyPrimEdgeMinDxM = 0.30F;
constexpr float kBodyPrimEdgeMinDispM = 1.50F;
constexpr float kBodyPrimEdgeMinDestM = 0.80F;
constexpr float kBodyPrimTurnMinDxM = 1.20F;
constexpr float kBodyPrimTurnMinDestM = 0.35F;
constexpr float kBodyPrimTurnMinSpanM = 1.50F;
constexpr size_t kShadowMinFramesOn = 2;
constexpr float kShadowMinAreaDbS = 1.5F;
constexpr int64_t kSplitMinDurMs = 580;
constexpr float kSplitMinAreaDbS = 5.8F;
constexpr size_t kSplitMinSamples = 8;
constexpr float kSplitMinPromDb = 4.5F;
constexpr float kSplitMaxValleyRatio = 0.65F;
constexpr int64_t kSplitMinPeakGapMs = 180;
constexpr size_t kSplitHalfMinSamples = 3;
constexpr float kSplitHalfMinAreaDbS = 1.8F;
constexpr int kSplitMaxDepth = 4;
constexpr float kSideBySidePeakMinDb = 19.0F;
constexpr float kSideBySideDeepFrameDb = 18.0F;
constexpr size_t kSideBySideMinDeepFrames = 2;
constexpr float kSideBySideMinMeanDb = 12.5F;
constexpr float kSideBySideMinAreaDbS = 7.5F;
constexpr float kSideBySideAreaPerPersonDbS = 4.8F;
constexpr uint8_t kSideBySideMaxPeople = 4;
constexpr size_t kDirHistorySize = 256;
constexpr int64_t kBidirPreWinMs = 1200;
constexpr int64_t kBidirPostWinMs = 1600;
constexpr float kBidirMinRatio = 0.26F;
constexpr size_t kBidirMinPostFrames = 3;
constexpr float kBidirBilateralMinRatio = 0.22F;
constexpr size_t kBidirBilateralMinEachFrames = 2;
constexpr size_t kBidirBilateralMinTotalFrames = 5;
constexpr float kBidirBilateralMinMaxDistM = 0.80F;
constexpr float kBidirMergedMinAreaDbS = 6.5F;
constexpr int64_t kBidirPairMaxGapMs = 1000;
constexpr int64_t kBidirCooldownMs = 1200;
constexpr float kBidirDepartMinAbsX = 0.35F;
constexpr float kBidirDepartMinV = 0.35F;
constexpr float kBidirApproachMinAbsX = 0.40F;
constexpr float kBidirApproachMinNegV = 0.35F;

constexpr float kClusterGapX = 0.65F;
constexpr float kPointCloudMaxY = 4.0F;
constexpr float kMinCrossingSpanM = 0.80F;
constexpr float kMinMotionVelocityMps = 0.45F;
constexpr float kShadowDirMaxAbsX = 3.0F;
constexpr float kShadowDirMinAbsX = 0.25F;
constexpr float kShadowDirMinAbsV = 0.35F;
constexpr float kShadowXvScoreMin = 0.10F;

constexpr size_t kMaxTrackSlots = 16;
constexpr size_t kMaxObsPerFrame = 16;

enum cross_side_t : uint8_t {
    kSideNone = 0,
    kSideNeg = 1,
    kSideMid = 2,
    kSidePos = 3,
};

struct __attribute__((packed)) counter_cfg_record_t {
    uint32_t magic;
    emotion_radar_counter_config_t cfg;
    uint32_t crc32;
};

struct __attribute__((packed)) counter_roi_record_t {
    uint32_t magic;
    emotion_radar_counter_roi_t roi;
    uint32_t crc32;
};

struct __attribute__((packed)) counter_val_record_t {
    uint32_t magic;
    uint32_t reset_epoch;
    uint32_t enter_count;
    uint32_t exit_count;
    uint32_t seq;
    uint32_t crc32;
};

struct rtc_counter_backup_t {
    uint32_t magic;
    uint32_t reset_epoch;
    uint32_t enter_count;
    uint32_t exit_count;
    uint32_t seq;
    uint32_t crc32;
};

struct track_slot_t {
    bool active;
    bool has_target;
    int32_t track_id;
    cross_side_t origin_side;
    float x;
    float vx;
    float y;
    float z;
    float min_x;
    float max_x;
    float max_v;
    int64_t first_ms;
    int64_t last_ms;
    int64_t counted_ms;
    uint32_t seen_frames;
};

struct filtered_pt_t {
    float x;
    float y;
    float z;
    float abs_v;
};

struct track_obs_t {
    float x;
    float y;
    float z;
    float max_v;
    int32_t track_id;
    bool from_target;
};

struct fft_sample_t {
    int64_t ts_ms;
    float gain_db;
};

struct shadow_pulse_t {
    bool active;
    int64_t start_ms;
    int64_t peak_ms;
    int64_t end_ms;
    float peak_sh;
    float area;
    float shadow_area;
    uint8_t multiplicity;
    bool weak_floor;
    bool from_door_body;
    bool from_body_primary;
};

struct body_sample_t {
    int64_t ts_ms;
    float gain_db;
    float near_db;
};

struct pulse_sample_t {
    int64_t ts_ms;
    float sh_db;
    float aux_sh_db;
    float lin_db;
};

struct xv_sample_t {
    int64_t ts_ms;
    float xv_sum;
    float xv_weight;
    float pos_xv;
    float neg_xv;
    bool post_pos_recede;
    bool post_neg_recede;
    bool pre_pos_approach;
    bool pre_neg_approach;
    float post_pos_max_x;
    float post_neg_max_x;
    float abs_v_sum;
    uint16_t abs_v_cnt;
};

struct x_sample_t {
    int64_t ts_ms;
    float med_x;
    float min_x;
    float max_x;
    float med_z;
};

RTC_NOINIT_ATTR rtc_counter_backup_t s_rtc_backup;

portMUX_TYPE s_counter_lock = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t s_nvs_mutex = nullptr;
bool s_initialized = false;
bool s_shutdown_registered = false;

emotion_radar_counter_config_t s_cfg = {};
emotion_radar_counter_roi_t s_roi = {};
emotion_radar_counter_state_t s_state = {};
uint32_t s_reset_epoch = 1;

bool s_dirty = false;
bool s_shadow_reset_pending = false;
int64_t s_first_dirty_ms = 0;
int64_t s_last_change_ms = 0;
uint32_t s_last_saved_enter = 0;
uint32_t s_last_saved_exit = 0;

/* Tracker & fusion states (owned exclusively by radar_task after init) */
track_slot_t s_tracks[kMaxTrackSlots] = {};
filtered_pt_t s_sorted_pts[EMOTION_RADAR_MAX_POINTS] = {};
float s_z_scratch[EMOTION_RADAR_MAX_POINTS] = {};
track_obs_t s_obs_buf[kMaxObsPerFrame] = {};

float s_fft_bg[EMOTION_RADAR_RANGE_FFT_BINS] = {};
float s_prev_fft[EMOTION_RADAR_RANGE_FFT_BINS] = {};
bool s_has_prev_fft = false;
int64_t s_static_quiet_since_ms = 0;
bool s_cur_weak_floor = false;
uint32_t s_bg_samples = 0;
bool s_fft_seen = false;
bool s_shadow_mode_active = false;
int64_t s_last_fft_ms = 0;
fft_sample_t s_fft_hist[kFftHistorySize] = {};
size_t s_fft_hist_head = 0;
float s_latest_fft_gain = 0.0F;

/* Body reflection history for weak-floor doorway multiplicity */
body_sample_t s_body_hist[kDirHistorySize] = {};
size_t s_body_head = 0;

/* Swinging/closing door leaf detection state */
int64_t s_door_mode_until_ms = 0;
bool s_in_door_mode = false;
bool s_in_body_primary_mode = false;

/* Shadow attenuation pulse detector state */
bool s_in_pulse = false;
uint8_t s_low_cnt = 0;
pulse_sample_t s_pulse_samples[kPulseSampleMax] = {};
size_t s_pulse_sample_cnt = 0;
shadow_pulse_t s_pending_pulses[kPendingPulseMax] = {};

/* Direction history ring buffers */
xv_sample_t s_xv_hist[kDirHistorySize] = {};
size_t s_xv_head = 0;
x_sample_t s_x_hist[kDirHistorySize] = {};
size_t s_x_head = 0;
int64_t s_last_bidir_end_ms = 0;

int64_t s_last_target_seen_ms = 0;
int64_t s_last_pc_active_ms = 0;

emotion_radar_counter_config_t default_config()
{
    emotion_radar_counter_config_t cfg = {};
    cfg.enabled = true;
    cfg.invert_x = true;
    cfg.door_x_center_m = 0.0F;
    cfg.hysteresis_half_m = 0.30F;
    cfg.door_y_min_m = -3.0F;
    cfg.door_y_max_m = 3.8F;
    cfg.door_z_min_m = -3.0F;
    cfg.door_z_max_m = 6.0F;
    cfg.fft_gate_db = 5.0F;
    return cfg;
}

emotion_radar_counter_roi_t default_roi()
{
    emotion_radar_counter_roi_t roi = {};
    roi.enabled = false;
    for (size_t i = 0; i < EMOTION_RADAR_COUNTER_ROI_ROWS; ++i) {
        roi.rows[i] = kRoiRowMask;
    }
    roi.x_min_m = -3.0F;
    roi.x_max_m = 3.0F;
    roi.z_min_m = -3.0F;
    roi.z_max_m = 3.0F;
    return roi;
}

bool valid_roi(const emotion_radar_counter_roi_t &r)
{
    return std::isfinite(r.x_min_m) && std::isfinite(r.x_max_m) &&
           std::isfinite(r.z_min_m) && std::isfinite(r.z_max_m) &&
           r.x_min_m >= -10.0F && r.x_max_m <= 10.0F && r.x_min_m < r.x_max_m &&
           r.z_min_m >= -10.0F && r.z_max_m <= 10.0F && r.z_min_m < r.z_max_m;
}

bool roi_has_any_cell(const emotion_radar_counter_roi_t &r)
{
    for (size_t i = 0; i < EMOTION_RADAR_COUNTER_ROI_ROWS; ++i) {
        if ((r.rows[i] & kRoiRowMask) != 0U) {
            return true;
        }
    }
    return false;
}

bool in_roi_mask(float x, float z, const emotion_radar_counter_roi_t &r)
{
    if (!r.enabled) {
        return true;
    }
    if (!std::isfinite(x) || !std::isfinite(z) ||
        x < r.x_min_m || x > r.x_max_m ||
        z < r.z_min_m || z > r.z_max_m) {
        return false;
    }
    const int row = std::clamp(
        static_cast<int>(std::floor((x - r.x_min_m) / (r.x_max_m - r.x_min_m) *
                                    static_cast<float>(EMOTION_RADAR_COUNTER_ROI_ROWS))),
        0, EMOTION_RADAR_COUNTER_ROI_ROWS - 1);
    const int col = std::clamp(
        static_cast<int>(std::floor((z - r.z_min_m) / (r.z_max_m - r.z_min_m) *
                                    static_cast<float>(EMOTION_RADAR_COUNTER_ROI_COLS))),
        0, EMOTION_RADAR_COUNTER_ROI_COLS - 1);
    return (r.rows[row] & (1U << col)) != 0U;
}

uint32_t calc_crc32(const void *data, size_t len)
{
    return esp_rom_crc32_le(0, static_cast<const uint8_t *>(data), len);
}

bool valid_config(const emotion_radar_counter_config_t &cfg)
{
    return std::isfinite(cfg.door_x_center_m) && std::isfinite(cfg.hysteresis_half_m) &&
           std::isfinite(cfg.door_y_min_m) && std::isfinite(cfg.door_y_max_m) &&
           std::isfinite(cfg.door_z_min_m) && std::isfinite(cfg.door_z_max_m) &&
           std::isfinite(cfg.fft_gate_db) &&
           cfg.door_x_center_m >= -3.0F && cfg.door_x_center_m <= 3.0F &&
           cfg.hysteresis_half_m >= 0.05F && cfg.hysteresis_half_m <= 2.0F &&
           cfg.door_y_min_m < cfg.door_y_max_m &&
           cfg.door_z_min_m < cfg.door_z_max_m &&
           cfg.fft_gate_db >= 0.0F && cfg.fft_gate_db <= 40.0F;
}

void write_rtc_backup_locked()
{
    s_rtc_backup.magic = kRtcMagic;
    s_rtc_backup.reset_epoch = s_reset_epoch;
    s_rtc_backup.enter_count = s_state.enter_count;
    s_rtc_backup.exit_count = s_state.exit_count;
    s_rtc_backup.seq = s_state.seq;
    s_rtc_backup.crc32 = calc_crc32(&s_rtc_backup, offsetof(rtc_counter_backup_t, crc32));
}

bool read_rtc_backup(rtc_counter_backup_t *out)
{
    rtc_counter_backup_t copy = s_rtc_backup;
    if (copy.magic != kRtcMagic) {
        return false;
    }
    const uint32_t expected = calc_crc32(&copy, offsetof(rtc_counter_backup_t, crc32));
    if (copy.crc32 != expected) {
        return false;
    }
    *out = copy;
    return true;
}

void counter_shutdown_handler(void)
{
    (void)emotion_radar_counter_flush_nvs();
}

cross_side_t classify_x(float x, const emotion_radar_counter_config_t &cfg)
{
    const float l = std::max(0.05F, cfg.hysteresis_half_m);
    if (x <= cfg.door_x_center_m - l) {
        return kSideNeg;
    }
    if (x >= cfg.door_x_center_m + l) {
        return kSidePos;
    }
    return kSideMid;
}

bool in_spatial_gate(float y, float z, const emotion_radar_counter_config_t &cfg)
{
    return std::isfinite(y) && std::isfinite(z) &&
           y >= cfg.door_y_min_m && y <= cfg.door_y_max_m &&
           z >= cfg.door_z_min_m && z <= cfg.door_z_max_m;
}

bool fft_window_has_pulse(int64_t now_ms, const emotion_radar_counter_config_t &cfg)
{
    if (cfg.fft_gate_db <= 0.1F) {
        return true;
    }
    if (!s_fft_seen || (now_ms - s_last_fft_ms) > 1000 || s_bg_samples < 10) {
        return true;
    }
    float max_gain = -1000.0F;
    bool found = false;
    for (size_t i = 0; i < kFftHistorySize; ++i) {
        const fft_sample_t &s = s_fft_hist[i];
        if (s.ts_ms > 0 && (now_ms - s.ts_ms) >= 0 && (now_ms - s.ts_ms) <= kFftPulseWindowMs) {
            if (!found || s.gain_db > max_gain) {
                max_gain = s.gain_db;
                found = true;
            }
        }
    }
    return !found || max_gain >= cfg.fft_gate_db;
}

void record_crossing(bool neg_to_pos, int64_t now_ms, const char *source,
                     int32_t id, float x, float y, float fft_gain, uint32_t delta = 1)
{
    const uint32_t step = (delta > 0) ? delta : 1;
    bool is_enter = false;
    uint32_t enter_v = 0;
    uint32_t exit_v = 0;
    int32_t net_v = 0;

    portENTER_CRITICAL(&s_counter_lock);
    is_enter = s_cfg.invert_x ? !neg_to_pos : neg_to_pos;
    if (is_enter) {
        s_state.enter_count += step;
    } else {
        s_state.exit_count += step;
    }
    s_state.net_count =
        static_cast<int32_t>(s_state.enter_count) - static_cast<int32_t>(s_state.exit_count);
    ++s_state.seq;
    if (!s_dirty) {
        s_dirty = true;
        s_first_dirty_ms = now_ms;
    }
    s_last_change_ms = now_ms;
    write_rtc_backup_locked();
    enter_v = s_state.enter_count;
    exit_v = s_state.exit_count;
    net_v = s_state.net_count;
    portEXIT_CRITICAL(&s_counter_lock);

    ESP_LOGI(kTag,
             "person %s x%" PRIu32 " (%s id=%" PRId32 " x=%.2f y=%.2f fft=%.1fdB) -> enter=%" PRIu32
             " exit=%" PRIu32 " net=%" PRId32,
             is_enter ? "ENTER" : "EXIT", step, source, id, x, y, fft_gain,
             enter_v, exit_v, net_v);
}

void prune_expired_tracks(int64_t now_ms)
{
    for (size_t s = 0; s < kMaxTrackSlots; ++s) {
        if (!s_tracks[s].active) {
            continue;
        }
        const bool likely_static_clutter =
            !s_tracks[s].has_target && s_tracks[s].seen_frames == 1 &&
            s_tracks[s].max_v <= 0.40F;
        const int64_t ttl_ms = likely_static_clutter ? kClutterExpireMs : kTrackExpireMs;
        if ((now_ms - s_tracks[s].last_ms) > ttl_ms) {
            s_tracks[s].active = false;
        }
    }
}

void process_observations(const track_obs_t *obs, size_t obs_count, int64_t now_ms,
                          const emotion_radar_counter_config_t &cfg)
{
    prune_expired_tracks(now_ms);
    if (obs == nullptr || obs_count == 0) {
        return;
    }

    const float l = std::max(0.05F, cfg.hysteresis_half_m);
    const float min_span = std::max(kMinCrossingSpanM, 2.2F * l);
    bool slot_matched[kMaxTrackSlots] = {};

    for (size_t i = 0; i < obs_count; ++i) {
        const track_obs_t &ob = obs[i];
        int best_idx = -1;
        float best_cost = 1e9F;

        if (ob.from_target && ob.track_id >= 0) {
            for (size_t s = 0; s < kMaxTrackSlots; ++s) {
                if (!s_tracks[s].active || slot_matched[s]) {
                    continue;
                }
                if (s_tracks[s].has_target && s_tracks[s].track_id == ob.track_id &&
                    std::fabs(ob.x - s_tracks[s].x) <= 1.50F) {
                    best_idx = static_cast<int>(s);
                    break;
                }
            }
        }

        if (best_idx < 0) {
            for (size_t s = 0; s < kMaxTrackSlots; ++s) {
                if (!s_tracks[s].active || slot_matched[s]) {
                    continue;
                }
                const float dt_s = std::max(0.0F, static_cast<float>(now_ms - s_tracks[s].last_ms) * 0.001F);
                const float clamped_vx = std::clamp(s_tracks[s].vx, -2.5F, 2.5F);
                const float pred_x = s_tracks[s].x + clamped_vx * std::min(dt_s, 0.50F);
                const float d = std::fabs(ob.x - pred_x);
                const float max_jump = std::min(1.35F, 0.65F + 1.20F * dt_s);
                if (d <= max_jump) {
                    const float cost = d + 0.50F * dt_s;
                    if (cost < best_cost) {
                        best_cost = cost;
                        best_idx = static_cast<int>(s);
                    }
                }
            }
        }

        if (best_idx < 0) {
            for (size_t s = 0; s < kMaxTrackSlots; ++s) {
                if (!s_tracks[s].active) {
                    best_idx = static_cast<int>(s);
                    break;
                }
            }
            if (best_idx < 0) {
                int64_t oldest = INT64_MAX;
                for (size_t s = 0; s < kMaxTrackSlots; ++s) {
                    if (s_tracks[s].last_ms < oldest) {
                        oldest = s_tracks[s].last_ms;
                        best_idx = static_cast<int>(s);
                    }
                }
            }
            if (best_idx < 0) {
                continue;
            }
            track_slot_t &slot = s_tracks[best_idx];
            slot = {};
            slot.active = true;
            slot.has_target = ob.from_target;
            slot.track_id = ob.track_id;
            const cross_side_t side = classify_x(ob.x, cfg);
            slot.origin_side = (side == kSideNeg || side == kSidePos) ? side : kSideNone;
            slot.x = ob.x;
            slot.vx = 0.0F;
            slot.y = ob.y;
            slot.z = ob.z;
            slot.min_x = ob.x;
            slot.max_x = ob.x;
            slot.max_v = ob.max_v;
            slot.first_ms = now_ms;
            slot.last_ms = now_ms;
            slot.seen_frames = 1;
            slot_matched[best_idx] = true;
            continue;
        }

        track_slot_t &slot = s_tracks[best_idx];
        slot_matched[best_idx] = true;
        const float dt_s = static_cast<float>(now_ms - slot.last_ms) * 0.001F;
        if (dt_s >= 0.025F) {
            const float inst_vx = std::clamp((ob.x - slot.x) / dt_s, -3.0F, 3.0F);
            slot.vx = 0.60F * slot.vx + 0.40F * inst_vx;
            ++slot.seen_frames;
        }
        if (ob.from_target) {
            slot.has_target = true;
            if (ob.track_id >= 0) {
                slot.track_id = ob.track_id;
            }
        }
        slot.x = ob.x;
        slot.y = ob.y;
        slot.z = ob.z;
        slot.min_x = std::min(slot.min_x, ob.x);
        slot.max_x = std::max(slot.max_x, ob.x);
        slot.max_v = std::max(slot.max_v, ob.max_v);
        slot.last_ms = now_ms;

        const cross_side_t side = classify_x(ob.x, cfg);
        if (slot.origin_side == kSideNone) {
            if (side == kSideNeg || side == kSidePos) {
                slot.origin_side = side;
            }
        } else if ((slot.origin_side == kSideNeg && side == kSidePos) ||
                   (slot.origin_side == kSidePos && side == kSideNeg)) {
            const float span = slot.max_x - slot.min_x;
            const bool motion_ok = slot.has_target || (slot.max_v >= kMinMotionVelocityMps);
            if (span >= min_span && slot.seen_frames >= 3 && motion_ok &&
                (slot.counted_ms == 0 || (now_ms - slot.counted_ms) >= kCountCooldownMs) &&
                fft_window_has_pulse(now_ms, cfg)) {
                const bool neg_to_pos = (slot.origin_side == kSideNeg);
                slot.counted_ms = now_ms;
                record_crossing(neg_to_pos, now_ms,
                                slot.has_target ? "0x0A08+0x0A04" : "0x0A08_pc",
                                slot.track_id, ob.x, ob.y, s_latest_fft_gain);
                slot.origin_side = side;
                slot.min_x = ob.x;
                slot.max_x = ob.x;
            }
        }
    }
}

}  // namespace

void emotion_radar_counter_init(void)
{
    if (s_nvs_mutex == nullptr) {
        s_nvs_mutex = xSemaphoreCreateMutex();
    }

    emotion_radar_counter_config_t loaded_cfg = default_config();
    counter_cfg_record_t cfg_rec = {};
    size_t cfg_len = sizeof(cfg_rec);
    if (emotion_nvs_get_blob(EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_COUNTER_CFG,
                             &cfg_rec, &cfg_len) == ESP_OK &&
        cfg_len == sizeof(cfg_rec) && cfg_rec.magic == kCfgMagic &&
        calc_crc32(&cfg_rec, offsetof(counter_cfg_record_t, crc32)) == cfg_rec.crc32 &&
        valid_config(cfg_rec.cfg)) {
        loaded_cfg = cfg_rec.cfg;
    }

    emotion_radar_counter_roi_t loaded_roi = default_roi();
    counter_roi_record_t roi_rec = {};
    size_t roi_len = sizeof(roi_rec);
    if (emotion_nvs_get_blob(EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_COUNTER_ROI,
                             &roi_rec, &roi_len) == ESP_OK &&
        roi_len == sizeof(roi_rec) && roi_rec.magic == kRoiMagic &&
        calc_crc32(&roi_rec, offsetof(counter_roi_record_t, crc32)) == roi_rec.crc32 &&
        valid_roi(roi_rec.roi)) {
        for (size_t i = 0; i < EMOTION_RADAR_COUNTER_ROI_ROWS; ++i) {
            roi_rec.roi.rows[i] &= kRoiRowMask;
        }
        loaded_roi = roi_rec.roi;
    }

    counter_val_record_t val_rec = {};
    size_t val_len = sizeof(val_rec);
    bool has_nvs_val = false;
    if (emotion_nvs_get_blob(EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_COUNTER_VAL,
                             &val_rec, &val_len) == ESP_OK &&
        val_len == sizeof(val_rec) && val_rec.magic == kValMagic &&
        calc_crc32(&val_rec, offsetof(counter_val_record_t, crc32)) == val_rec.crc32) {
        has_nvs_val = true;
    }

    uint32_t enter_v = has_nvs_val ? val_rec.enter_count : 0;
    uint32_t exit_v = has_nvs_val ? val_rec.exit_count : 0;
    uint32_t seq_v = has_nvs_val ? val_rec.seq : 0;
    uint32_t epoch_v = has_nvs_val && val_rec.reset_epoch != 0 ? val_rec.reset_epoch : 1;
    bool restored_from_rtc = false;

    rtc_counter_backup_t rtc = {};
    if (esp_reset_reason() != ESP_RST_POWERON && read_rtc_backup(&rtc) &&
        rtc.reset_epoch == epoch_v && rtc.seq > seq_v) {
        enter_v = rtc.enter_count;
        exit_v = rtc.exit_count;
        seq_v = rtc.seq;
        restored_from_rtc = true;
    }

    const int64_t now_ms = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_counter_lock);
    s_cfg = loaded_cfg;
    s_roi = loaded_roi;
    s_reset_epoch = epoch_v;
    s_state.enter_count = enter_v;
    s_state.exit_count = exit_v;
    s_state.net_count = static_cast<int32_t>(enter_v) - static_cast<int32_t>(exit_v);
    s_state.seq = seq_v;
    s_last_saved_enter = has_nvs_val ? val_rec.enter_count : 0;
    s_last_saved_exit = has_nvs_val ? val_rec.exit_count : 0;
    if (restored_from_rtc) {
        s_dirty = true;
        s_first_dirty_ms = now_ms;
        s_last_change_ms = now_ms;
    } else {
        s_dirty = false;
    }
    write_rtc_backup_locked();
    s_initialized = true;
    portEXIT_CRITICAL(&s_counter_lock);

    if (!s_shutdown_registered) {
        if (esp_register_shutdown_handler(counter_shutdown_handler) == ESP_OK) {
            s_shutdown_registered = true;
        }
    }

    ESP_LOGI(kTag,
             "people counter initialized (%s): enter=%" PRIu32 " exit=%" PRIu32
             " net=%" PRId32 " invert_x=%s L=%.2f fft_gate=%.1fdB",
             restored_from_rtc ? "RTC" : (has_nvs_val ? "NVS" : "default"),
             enter_v, exit_v, static_cast<int32_t>(enter_v) - static_cast<int32_t>(exit_v),
             loaded_cfg.invert_x ? "true" : "false",
             loaded_cfg.hysteresis_half_m, loaded_cfg.fft_gate_db);
}

void push_xv_sample(int64_t ts_ms, float xv_sum, float xv_weight, float pos_xv, float neg_xv,
                    bool post_pos_recede, bool post_neg_recede,
                    bool pre_pos_approach, bool pre_neg_approach,
                    float post_pos_max_x, float post_neg_max_x,
                    float abs_v_sum, uint16_t abs_v_cnt)
{
    s_xv_hist[s_xv_head] = {ts_ms, xv_sum, xv_weight, pos_xv, neg_xv,
                            post_pos_recede, post_neg_recede,
                            pre_pos_approach, pre_neg_approach,
                            post_pos_max_x, post_neg_max_x,
                            abs_v_sum, abs_v_cnt};
    s_xv_head = (s_xv_head + 1) % kDirHistorySize;
}

void push_x_sample(int64_t ts_ms, float med_x, float min_x, float max_x, float med_z)
{
    s_x_hist[s_x_head] = {ts_ms, med_x, min_x, max_x, med_z};
    s_x_head = (s_x_head + 1) % kDirHistorySize;
}

float trimmed_mean_small(const float *vals, size_t n)
{
    if (n == 0) {
        return 0.0F;
    }
    float tmp[5] = {};
    const size_t cnt = std::min<size_t>(n, 5);
    for (size_t i = 0; i < cnt; ++i) {
        tmp[i] = vals[i];
    }
    std::sort(tmp, tmp + cnt);
    if (cnt >= 4) {
        float sum = 0.0F;
        for (size_t i = 1; i + 1 < cnt; ++i) {
            sum += tmp[i];
        }
        return sum / static_cast<float>(cnt - 2);
    }
    float sum = 0.0F;
    for (size_t i = 0; i < cnt; ++i) {
        sum += tmp[i];
    }
    return sum / static_cast<float>(cnt);
}

void enqueue_pending_pulse(int64_t start_ms, int64_t peak_ms, int64_t end_ms,
                           float peak_sh, float area, uint8_t multiplicity,
                           bool weak_floor, bool from_door_body,
                           bool from_body_primary = false,
                           float shadow_area = 0.0F)
{
    size_t slot = 0;
    int64_t oldest = INT64_MAX;
    for (size_t i = 0; i < kPendingPulseMax; ++i) {
        if (!s_pending_pulses[i].active) {
            slot = i;
            break;
        }
        if (s_pending_pulses[i].peak_ms < oldest) {
            oldest = s_pending_pulses[i].peak_ms;
            slot = i;
        }
    }
    s_pending_pulses[slot] = {true, start_ms, peak_ms, end_ms, peak_sh, area, shadow_area,
                              multiplicity, weak_floor, from_door_body, from_body_primary};
}

void finalize_pending_pulses(int64_t now_ms, const emotion_radar_counter_config_t &cfg,
                             const emotion_radar_counter_roi_t &roi)
{
    while (true) {
        int best_i = -1;
        int64_t earliest_start = INT64_MAX;
        for (size_t i = 0; i < kPendingPulseMax; ++i) {
            const shadow_pulse_t &cand = s_pending_pulses[i];
            if (!cand.active) {
                continue;
            }
            int64_t eff_end = cand.end_ms;
            if (!cand.from_body_primary && cand.multiplicity == 1 && !cand.from_door_body &&
                cand.area < kBidirMergedMinAreaDbS) {
                for (size_t j = 0; j < kPendingPulseMax; ++j) {
                    if (j == i) {
                        continue;
                    }
                    const shadow_pulse_t &q = s_pending_pulses[j];
                    if (q.active && !q.from_body_primary && !q.from_door_body &&
                        q.start_ms >= cand.end_ms &&
                        (q.start_ms - cand.end_ms) <= kBidirPairMaxGapMs &&
                        q.area < kBidirMergedMinAreaDbS && q.multiplicity == 1) {
                        eff_end = std::max(eff_end, q.end_ms);
                    }
                }
            }
            const int64_t post_wait = cand.from_body_primary ? kBodyPrimPostWinMs : kBidirPostWinMs;
            if (now_ms < (eff_end + post_wait) || now_ms < (cand.peak_ms + 550)) {
                continue;
            }
            if (cand.start_ms < earliest_start) {
                earliest_start = cand.start_ms;
                best_i = static_cast<int>(i);
            }
        }
        if (best_i < 0) {
            break;
        }

        shadow_pulse_t &p = s_pending_pulses[best_i];
        if (roi.enabled && !roi_has_any_cell(roi)) {
            p.active = false;
            continue;
        }
        if (p.from_body_primary) {
            const int64_t win_lo = p.start_ms - 1000;
            const int64_t win_hi = p.end_ms + 1200;
            const int64_t bi_lo = p.start_ms - kBodyPrimBidirPreWinMs;
            const int64_t bi_hi = p.end_ms + kBodyPrimBidirPostWinMs;
            const int64_t t_mid = (p.start_ms + p.end_ms) / 2;

            float num = 0.0F;
            float den = 0.0F;
            float pos_xv_bi = 0.0F;
            float neg_xv_bi = 0.0F;
            size_t n_frames = 0;
            size_t pre_pos_appr_frames = 0;
            size_t pre_neg_appr_frames = 0;
            size_t post_pos_frames = 0;
            size_t post_neg_frames = 0;
            float max_pos_x = 0.0F;
            float max_neg_x = 0.0F;
            float v_sum = 0.0F;
            uint32_t v_cnt = 0;
            for (size_t k = 0; k < kDirHistorySize; ++k) {
                const xv_sample_t &s = s_xv_hist[k];
                if (s.ts_ms <= 0) {
                    continue;
                }
                if (s.ts_ms >= win_lo && s.ts_ms <= win_hi && s.xv_weight > 0.0F) {
                    num += s.xv_sum;
                    den += s.xv_weight;
                    ++n_frames;
                }
                if (s.ts_ms >= bi_lo && s.ts_ms <= bi_hi && s.xv_weight > 0.0F) {
                    pos_xv_bi += s.pos_xv;
                    neg_xv_bi += s.neg_xv;
                }
                if (s.ts_ms >= p.start_ms && s.ts_ms <= p.end_ms && s.abs_v_cnt > 0) {
                    v_sum += s.abs_v_sum;
                    v_cnt += s.abs_v_cnt;
                }
                if (s.ts_ms >= bi_lo && s.ts_ms <= t_mid) {
                    if (s.pre_pos_approach) {
                        ++pre_pos_appr_frames;
                    }
                    if (s.pre_neg_approach) {
                        ++pre_neg_appr_frames;
                    }
                }
                if (s.ts_ms >= p.start_ms && s.ts_ms <= bi_hi) {
                    if (s.post_pos_recede) {
                        ++post_pos_frames;
                        max_pos_x = std::max(max_pos_x, s.post_pos_max_x);
                    }
                    if (s.post_neg_recede) {
                        ++post_neg_frames;
                        max_neg_x = std::max(max_neg_x, s.post_neg_max_x);
                    }
                }
            }

            float pos_r1 = -9.0F, pos_r2 = -9.0F;
            size_t pos_rc = 0;
            float neg_r1 = -9.0F, neg_r2 = -9.0F;
            size_t neg_rc = 0;
            for (size_t k = 0; k < kDirHistorySize; ++k) {
                const x_sample_t &s = s_x_hist[k];
                if (s.ts_ms <= 0 || s.ts_ms < win_lo || s.ts_ms > win_hi) {
                    continue;
                }
                const float pr = s.max_x - cfg.door_x_center_m;
                const float nr = -(s.min_x - cfg.door_x_center_m);
                ++pos_rc;
                if (pr > pos_r1) { pos_r2 = pos_r1; pos_r1 = pr; }
                else if (pr > pos_r2) { pos_r2 = pr; }
                ++neg_rc;
                if (nr > neg_r1) { neg_r2 = neg_r1; neg_r1 = nr; }
                else if (nr > neg_r2) { neg_r2 = nr; }
            }
            const float pos_reach = (pos_rc >= 2) ? pos_r2 : ((pos_rc == 1) ? pos_r1 : -9.0F);
            const float neg_reach = (neg_rc >= 2) ? neg_r2 : ((neg_rc == 1) ? neg_r1 : -9.0F);

            const float avg_v = (v_cnt > 0) ? (v_sum / static_cast<float>(v_cnt)) : kBodyPrimSpeedRefMps;
            const float v_clamped = std::clamp(avg_v, kBodyPrimSpeedMinMps, kBodyPrimSpeedMaxMps);
            const float v_factor = std::pow(v_clamped / kBodyPrimSpeedRefMps, kBodyPrimSpeedExp);
            const float eff_area = p.area * v_factor + kBodyPrimShadowWeight * p.shadow_area;
            const uint32_t mult = static_cast<uint32_t>(std::clamp<long>(
                std::lround((eff_area - kBodyPrimAreaOffsetDbS) / kBodyPrimAreaPerPersonDbS),
                1L, static_cast<long>(kBodyPrimMaxPeople)));

            // Chronological pre/post displacement (dx, dz, disp) using 1-trimmed mean
            float pre_x[5] = {}, pre_z[5] = {};
            size_t pre_cnt = 0;
            float post_x[5] = {}, post_z[5] = {};
            size_t post_total = 0;
            float near_x[5] = {}, near_z[5] = {};
            size_t near_total = 0;
            const int64_t disp_lo = p.start_ms - kBodyPrimDispWinMs;
            const int64_t disp_hi = p.end_ms + kBodyPrimDispWinMs;
            const int64_t near_hi = p.end_ms + kBodyPrimNearDispPostMs;
            for (size_t i = 0; i < kDirHistorySize; ++i) {
                const size_t idx = (s_x_head + i) % kDirHistorySize;
                const x_sample_t &s = s_x_hist[idx];
                if (s.ts_ms <= 0) {
                    continue;
                }
                if (s.ts_ms >= disp_lo && s.ts_ms <= t_mid && pre_cnt < 5) {
                    pre_x[pre_cnt] = s.med_x;
                    pre_z[pre_cnt] = s.med_z;
                    ++pre_cnt;
                }
                if (s.ts_ms >= t_mid && s.ts_ms <= disp_hi) {
                    post_x[post_total % 5] = s.med_x;
                    post_z[post_total % 5] = s.med_z;
                    ++post_total;
                }
                if (s.ts_ms >= t_mid && s.ts_ms <= near_hi) {
                    near_x[near_total % 5] = s.med_x;
                    near_z[near_total % 5] = s.med_z;
                    ++near_total;
                }
            }
            const size_t post_cnt = std::min<size_t>(5, post_total);
            const bool has_disp = (pre_cnt >= 2 && post_cnt >= 2);
            float dx = 0.0F, dz = 0.0F, disp = 0.0F;
            if (has_disp) {
                dx = trimmed_mean_small(post_x, post_cnt) - trimmed_mean_small(pre_x, pre_cnt);
                dz = trimmed_mean_small(post_z, post_cnt) - trimmed_mean_small(pre_z, pre_cnt);
                disp = std::hypot(dx, dz);
            }
            const size_t near_cnt = std::min<size_t>(5, near_total);
            const bool has_near = (pre_cnt >= 2 && near_cnt >= 2);
            float dx_near = 0.0F, dz_near = 0.0F, disp_near = 0.0F;
            if (has_near) {
                dx_near = trimmed_mean_small(near_x, near_cnt) - trimmed_mean_small(pre_x, pre_cnt);
                dz_near = trimmed_mean_small(near_z, near_cnt) - trimmed_mean_small(pre_z, pre_cnt);
                disp_near = std::hypot(dx_near, dz_near);
            }
            const bool use_near = has_near && (!has_disp || disp_near > disp + 0.35F);
            const bool has_use_disp = use_near ? has_near : has_disp;
            const float use_dx = use_near ? dx_near : dx;
            const float use_dz = use_near ? dz_near : dz;
            const float use_disp = use_near ? disp_near : disp;

            const float tot_bi = pos_xv_bi + neg_xv_bi;
            const float min_r = (tot_bi > 1e-6F) ? (std::min(pos_xv_bi, neg_xv_bi) / tot_bi) : 0.0F;
            const bool four_quad_bidir =
                (pre_pos_appr_frames >= 3) && (pre_neg_appr_frames >= 3) &&
                (post_pos_frames >= 3) && (post_neg_frames >= 3) &&
                (max_pos_x >= 0.80F) && (max_neg_x >= 0.80F) &&
                (min_r >= kBodyPrimBidirFourQuadMinRatio);
            const bool is_bidir =
                (pos_reach >= 0.60F) && (neg_reach >= 0.60F) &&
                (four_quad_bidir ||
                 ((min_r >= kBodyPrimBidirMinRatio) &&
                  (post_pos_frames >= 3) && (post_neg_frames >= 3) &&
                  (max_pos_x >= 0.80F) && (max_neg_x >= 0.80F) &&
                  ((pre_neg_appr_frames >= 3) ||
                   ((mult >= 2U) && (max_pos_x >= 1.20F) && (max_neg_x >= 1.20F)))));
            if (is_bidir) {
                const uint32_t eff_mult = std::max<uint32_t>(mult, 2U);
                uint32_t pos_cnt = static_cast<uint32_t>(
                    std::lround(static_cast<float>(eff_mult) * (pos_xv_bi / tot_bi)));
                pos_cnt = std::clamp<uint32_t>(pos_cnt, 1U, eff_mult - 1U);
                const uint32_t neg_cnt = eff_mult - pos_cnt;
                ESP_LOGD(kTag,
                         "body bidir crossing (lin=%.1f sh=%.1f eff=%.1f v=%.2f r=%.2f pre=%u/%u pst=%u/%u pos=%.2f neg=%.2f -> %u/%u)",
                         p.area, p.shadow_area, eff_area, avg_v, min_r,
                         static_cast<unsigned>(pre_pos_appr_frames),
                         static_cast<unsigned>(pre_neg_appr_frames),
                         static_cast<unsigned>(post_pos_frames),
                         static_cast<unsigned>(post_neg_frames), pos_reach, neg_reach,
                         pos_cnt, neg_cnt);
                record_crossing(true, now_ms, "0x0E02_body_cross", -1, min_r, eff_area, p.peak_sh, pos_cnt);
                record_crossing(false, now_ms, "0x0E02_body_cross", -1, -min_r, eff_area, p.peak_sh, neg_cnt);
            } else {
                const float score = (den > 1e-6F) ? (num / den) : 0.0F;
                bool has_dir = false;
                bool neg_to_pos = false;
                const char *dir_src = "0x0E02_body";
                float dir_metric = score;

                if (has_use_disp && std::fabs(use_dz) >= kBodyPrimSideTurnMinDzM &&
                    std::fabs(use_dx) >= kBodyPrimSideTurnMinDxM &&
                    std::fabs(score) < kBodyPrimSideTurnMaxXv) {
                    has_dir = true;
                    neg_to_pos = (use_dx > 0.0F);
                    dir_src = "0x0E02_body_turn";
                    dir_metric = use_dx;
                } else if (n_frames >= 2 && std::fabs(score) >= 0.12F) {
                    has_dir = true;
                    neg_to_pos = (score > 0.0F);
                } else if (has_use_disp && std::fabs(use_dx) >= kBodyPrimEdgeMinDxM &&
                           use_disp >= 1.20F) {
                    has_dir = true;
                    neg_to_pos = (use_dx > 0.0F);
                    dir_src = "0x0E02_body_disp";
                    dir_metric = use_dx;
                } else {
                    float sum_t = 0.0F, sum_x = 0.0F;
                    size_t cnt = 0;
                    for (size_t k = 0; k < kDirHistorySize; ++k) {
                        const x_sample_t &s = s_x_hist[k];
                        if (s.ts_ms > 0 && s.ts_ms >= win_lo && s.ts_ms <= win_hi) {
                            sum_t += static_cast<float>(s.ts_ms - p.peak_ms) * 0.001F;
                            sum_x += s.med_x;
                            ++cnt;
                        }
                    }
                    if (cnt >= 2) {
                        const float mt = sum_t / static_cast<float>(cnt);
                        const float mx = sum_x / static_cast<float>(cnt);
                        float cov = 0.0F, var = 0.0F;
                        for (size_t k = 0; k < kDirHistorySize; ++k) {
                            const x_sample_t &s = s_x_hist[k];
                            if (s.ts_ms > 0 && s.ts_ms >= win_lo && s.ts_ms <= win_hi) {
                                const float dt = static_cast<float>(s.ts_ms - p.peak_ms) * 0.001F - mt;
                                cov += dt * (s.med_x - mx);
                                var += dt * dt;
                            }
                        }
                        const float slope = (var > 1e-6F) ? (cov / var) : 0.0F;
                        if (std::fabs(slope) >= 0.15F) {
                            has_dir = true;
                            neg_to_pos = (slope > 0.0F);
                            dir_src = "0x0E02_body_x";
                            dir_metric = slope;
                        }
                    }
                }

                if (has_dir) {
                    const float orig_r = neg_to_pos ? neg_reach : pos_reach;
                    const float dest_r = neg_to_pos ? pos_reach : neg_reach;
                    const bool normal_reach = (orig_r >= kBodyPrimCrossMinOrigM) &&
                                              (dest_r >= kBodyPrimCrossMinDestM) &&
                                              ((orig_r + dest_r) >= kBodyPrimCrossMinSpanM);
                    const bool turn_reach = has_use_disp &&
                                            (std::fabs(use_dx) >= kBodyPrimTurnMinDxM) &&
                                            ((use_dx > 0.0F) == neg_to_pos) &&
                                            (orig_r >= kBodyPrimCrossMinOrigM) &&
                                            (dest_r >= kBodyPrimTurnMinDestM) &&
                                            ((orig_r + dest_r) >= kBodyPrimTurnMinSpanM);
                    const bool edge_reach = has_use_disp &&
                                            (std::fabs(use_dx) >= kBodyPrimEdgeMinDxM) &&
                                            ((use_dx > 0.0F) == neg_to_pos) &&
                                            (use_disp >= kBodyPrimEdgeMinDispM) &&
                                            (std::max(orig_r, dest_r) >= kBodyPrimEdgeMinDestM);
                    if (normal_reach || turn_reach || edge_reach) {
                        ESP_LOGD(kTag,
                                 "body crossing (%s lin=%.1f sh=%.1f v=%.2f eff=%.1f mult=%u xv=%.2f dx=%.2f dz=%.2f orig=%.2f dest=%.2f)",
                                 dir_src, p.area, p.shadow_area, avg_v, eff_area, mult,
                                 score, use_dx, use_dz, orig_r, dest_r);
                        record_crossing(neg_to_pos, now_ms, dir_src, -1, dir_metric, eff_area, p.peak_sh, mult);
                    } else {
                        ESP_LOGD(kTag,
                                 "body pulse rejected by reach (orig=%.2f dest=%.2f span=%.2f dx=%.2f dz=%.2f eff=%.1f peak=%.1f)",
                                 orig_r, dest_r, orig_r + dest_r, use_dx, use_dz, eff_area, p.peak_sh);
                    }
                } else {
                    ESP_LOGD(kTag,
                             "body pulse rejected by dir (xv=%.2f frames=%u dx=%.2f dz=%.2f eff=%.1f peak=%.1f)",
                             score, static_cast<unsigned>(n_frames), use_dx, use_dz, eff_area, p.peak_sh);
                }
            }
            p.active = false;
            continue;
        }
        if (roi.enabled && p.from_door_body) {
            const int64_t r_lo = p.start_ms - 1000;
            const int64_t r_hi = p.end_ms + 1000;
            bool has_roi_sample = false;
            for (size_t k = 0; k < kDirHistorySize; ++k) {
                if ((s_x_hist[k].ts_ms >= r_lo && s_x_hist[k].ts_ms <= r_hi) ||
                    (s_xv_hist[k].ts_ms >= r_lo && s_xv_hist[k].ts_ms <= r_hi)) {
                    has_roi_sample = true;
                    break;
                }
            }
            if (!has_roi_sample) {
                ESP_LOGD(kTag, "door_body pulse suppressed by empty ROI evidence");
                p.active = false;
                continue;
            }
        }
        int partner_idx = -1;
        int64_t partner_start = INT64_MAX;
        if (p.multiplicity == 1 && !p.from_door_body && p.area < kBidirMergedMinAreaDbS) {
            for (size_t j = 0; j < kPendingPulseMax; ++j) {
                if (static_cast<int>(j) == best_i) {
                    continue;
                }
                const shadow_pulse_t &q = s_pending_pulses[j];
                if (!q.active || q.from_door_body || q.start_ms < p.end_ms ||
                    (q.start_ms - p.end_ms) > kBidirPairMaxGapMs ||
                    q.area >= kBidirMergedMinAreaDbS || q.multiplicity != 1) {
                    continue;
                }
                if (q.start_ms < partner_start) {
                    partner_start = q.start_ms;
                    partner_idx = static_cast<int>(j);
                }
            }
        }

        const int64_t eff_end =
            (partner_idx >= 0) ? s_pending_pulses[partner_idx].end_ms : p.end_ms;
        const int64_t t_mid = (p.start_ms + eff_end) / 2;
        const int64_t bi_start = p.start_ms - kBidirPreWinMs;
        const int64_t bi_end = eff_end + kBidirPostWinMs;

        float pos_xv_sum = 0.0F;
        float neg_xv_sum = 0.0F;
        size_t post_pos_frames = 0;
        size_t post_neg_frames = 0;
        float max_pos_x = 0.0F;
        float max_neg_x = 0.0F;
        for (size_t k = 0; k < kDirHistorySize; ++k) {
            const xv_sample_t &s = s_xv_hist[k];
            if (s.ts_ms <= 0) {
                continue;
            }
            if (s.ts_ms >= bi_start && s.ts_ms <= bi_end) {
                pos_xv_sum += s.pos_xv;
                neg_xv_sum += s.neg_xv;
            }
            if (s.ts_ms >= t_mid && s.ts_ms <= bi_end) {
                if (s.post_pos_recede) {
                    ++post_pos_frames;
                    max_pos_x = std::max(max_pos_x, s.post_pos_max_x);
                }
                if (s.post_neg_recede) {
                    ++post_neg_frames;
                    max_neg_x = std::max(max_neg_x, s.post_neg_max_x);
                }
            }
        }

        const float tot_bi = pos_xv_sum + neg_xv_sum;
        const float min_r = (tot_bi > 1e-6F) ? (std::min(pos_xv_sum, neg_xv_sum) / tot_bi) : 0.0F;
        const bool bilateral_depart =
            (post_pos_frames >= kBidirBilateralMinEachFrames) &&
            (post_neg_frames >= kBidirBilateralMinEachFrames) &&
            ((post_pos_frames + post_neg_frames) >= kBidirBilateralMinTotalFrames) &&
            (max_pos_x >= kBidirBilateralMinMaxDistM) &&
            (max_neg_x >= kBidirBilateralMinMaxDistM);
        const bool balanced_bidir =
            (min_r >= kBidirMinRatio) && (post_pos_frames >= kBidirMinPostFrames) &&
            (post_neg_frames >= kBidirMinPostFrames) &&
            (max_pos_x >= kBidirBilateralMinMaxDistM) &&
            (max_neg_x >= kBidirBilateralMinMaxDistM);
        const bool is_bidir = p.from_door_body
                                  ? ((min_r >= kDoorBodyBidirMinRatio) &&
                                     (post_pos_frames >= kDoorBodyBidirMinPostFrames) &&
                                     (post_neg_frames >= kDoorBodyBidirMinPostFrames))
                                  : (balanced_bidir ||
                                     (bilateral_depart && (min_r >= kBidirBilateralMinRatio)));

        if (is_bidir) {
            if (p.multiplicity >= 2 || p.area >= kBidirMergedMinAreaDbS) {
                const uint32_t extra =
                    (p.multiplicity > 2) ? static_cast<uint32_t>(p.multiplicity - 2) : 0U;
                const uint32_t pos_cnt = 1U + ((pos_xv_sum >= neg_xv_sum) ? extra : 0U);
                const uint32_t neg_cnt = 1U + ((neg_xv_sum > pos_xv_sum) ? extra : 0U);
                ESP_LOGD(kTag,
                         "bidir crossing (a=%.2f r=%.2f pst=%u/%u mx=%.2f/%.2f)",
                         p.area, min_r, static_cast<unsigned>(post_pos_frames),
                         static_cast<unsigned>(post_neg_frames), max_pos_x, max_neg_x);
                record_crossing(true, now_ms, "0x0E02_cross", -1, min_r, p.peak_sh, p.peak_sh,
                                pos_cnt);
                record_crossing(false, now_ms, "0x0E02_cross", -1, -min_r, p.peak_sh, p.peak_sh,
                                neg_cnt);
                s_last_bidir_end_ms = p.end_ms;
                p.active = false;
                continue;
            }

            if (partner_idx >= 0) {
                shadow_pulse_t &q = s_pending_pulses[partner_idx];
                ESP_LOGD(kTag,
                         "bidir crossing pair (r=%.2f pst=%u/%u mx=%.2f/%.2f)",
                         min_r, static_cast<unsigned>(post_pos_frames),
                         static_cast<unsigned>(post_neg_frames), max_pos_x, max_neg_x);
                record_crossing(true, now_ms, "0x0E02_cross_pair", -1, min_r, p.peak_sh, p.peak_sh,
                                1U);
                record_crossing(false, now_ms, "0x0E02_cross_pair", -1, -min_r, q.peak_sh, q.peak_sh,
                                1U);
                s_last_bidir_end_ms = q.end_ms;
                p.active = false;
                q.active = false;
                continue;
            }
            if (s_last_bidir_end_ms > 0 && (p.start_ms - s_last_bidir_end_ms) <= kBidirCooldownMs) {
                ESP_LOGD(kTag, "shadow pulse suppressed after bidir crossing (gap=%" PRId64 "ms)",
                         p.start_ms - s_last_bidir_end_ms);
                p.active = false;
                continue;
            }
        }

        uint8_t mult = p.multiplicity;
        if (mult == 1 && p.weak_floor && !p.from_door_body && partner_idx < 0) {
            const int64_t b_start = p.start_ms - 1000;
            const int64_t b_end = p.end_ms + 1000;
            float b_area = 0.0F;
            int64_t b_first_ms = 0;
            int64_t b_last_ms = 0;
            int64_t prev_ts = 0;
            size_t b_cnt = 0;
            size_t near_ge5_cnt = 0;
            float near_max = 0.0F;
            for (size_t i = 0; i < kDirHistorySize; ++i) {
                const size_t idx = (s_body_head + i) % kDirHistorySize;
                const body_sample_t &bs = s_body_hist[idx];
                if (bs.ts_ms <= 0 || bs.ts_ms < b_start || bs.ts_ms > b_end) {
                    continue;
                }
                if (bs.near_db >= kBodyNearActiveDb) {
                    ++near_ge5_cnt;
                }
                if (bs.near_db > near_max) {
                    near_max = bs.near_db;
                }
                if (bs.gain_db >= kBodyActiveGainDb) {
                    float dt_s = 0.066F;
                    if (prev_ts > 0 && bs.ts_ms > prev_ts) {
                        dt_s = std::clamp(static_cast<float>(bs.ts_ms - prev_ts) * 0.001F,
                                          0.020F, 0.150F);
                    }
                    b_area += bs.gain_db * dt_s;
                    if (b_cnt == 0) {
                        b_first_ms = bs.ts_ms;
                    }
                    b_last_ms = bs.ts_ms;
                    prev_ts = bs.ts_ms;
                    ++b_cnt;
                }
            }
            const int64_t b_dur_ms = (b_cnt > 0) ? (b_last_ms - b_first_ms) : 0;
            if (b_cnt >= 4 && b_dur_ms >= kBodyMinDurMs && b_area >= kBodyMinAreaDbS &&
                near_ge5_cnt >= kBodyNearMinFrames && near_max >= kBodyNearMinPeakDb) {
                const long est = std::lround(b_area / kBodyAreaPerPersonDbS);
                mult = static_cast<uint8_t>(
                    std::clamp<long>(est, 2L, static_cast<long>(kSideBySideMaxPeople)));
                ESP_LOGD(kTag,
                         "weak-floor body-reflection multiplicity: mult=%u (area=%.2f dur=%" PRId64 "ms cnt=%u near_max=%.1f near_cnt=%u)",
                         static_cast<unsigned>(mult), b_area, b_dur_ms,
                         static_cast<unsigned>(b_cnt), near_max,
                         static_cast<unsigned>(near_ge5_cnt));
            }
        }

        const int64_t win_start = p.start_ms - 550;
        const int64_t win_end = p.end_ms + 750;

        float num = 0.0F;
        float den = 0.0F;
        size_t n_frames = 0;
        for (size_t k = 0; k < kDirHistorySize; ++k) {
            const xv_sample_t &s = s_xv_hist[k];
            if (s.ts_ms > 0 && s.ts_ms >= win_start && s.ts_ms <= win_end) {
                num += s.xv_sum;
                den += s.xv_weight;
                ++n_frames;
            }
        }

        auto check_crossing_reach = [&](bool neg_to_pos, bool require_depart) -> bool {
            if (p.from_door_body) {
                return true;
            }
            const float s_dir = neg_to_pos ? 1.0F : -1.0F;
            const int64_t r_start = p.start_ms - kCrossReachWinMs;
            const int64_t r_end = p.end_ms + kCrossReachWinMs;
            float orig1 = -9.0F;
            float orig2 = -9.0F;
            size_t orig_cnt = 0;
            float dest1 = -9.0F;
            float dest2 = -9.0F;
            size_t dest_cnt = 0;
            for (size_t k = 0; k < kDirHistorySize; ++k) {
                const x_sample_t &s = s_x_hist[k];
                if (s.ts_ms <= 0) {
                    continue;
                }
                if (s.ts_ms >= r_start && s.ts_ms <= p.peak_ms) {
                    const float ox = neg_to_pos ? (s.min_x - cfg.door_x_center_m)
                                                : (s.max_x - cfg.door_x_center_m);
                    const float v = -s_dir * ox;
                    ++orig_cnt;
                    if (v > orig1) {
                        orig2 = orig1;
                        orig1 = v;
                    } else if (v > orig2) {
                        orig2 = v;
                    }
                }
                if (s.ts_ms >= p.peak_ms && s.ts_ms <= r_end) {
                    const float dx = neg_to_pos ? (s.max_x - cfg.door_x_center_m)
                                                : (s.min_x - cfg.door_x_center_m);
                    const float v = s_dir * dx;
                    ++dest_cnt;
                    if (v > dest1) {
                        dest2 = dest1;
                        dest1 = v;
                    } else if (v > dest2) {
                        dest2 = v;
                    }
                }
            }
            const float orig_reach = (orig_cnt >= 2) ? orig2 : ((orig_cnt == 1) ? orig1 : -9.0F);
            const float dest_reach = (dest_cnt >= 2) ? dest2 : ((dest_cnt == 1) ? dest1 : -9.0F);
            float dep_mx = 0.0F;
            if (require_depart) {
                for (size_t k = 0; k < kDirHistorySize; ++k) {
                    const xv_sample_t &s = s_xv_hist[k];
                    if (s.ts_ms > 0 && s.ts_ms >= p.peak_ms && s.ts_ms <= r_end) {
                        if (neg_to_pos ? s.post_pos_recede : s.post_neg_recede) {
                            dep_mx = std::max(dep_mx,
                                              neg_to_pos ? s.post_pos_max_x : s.post_neg_max_x);
                        }
                    }
                }
            }
            const bool depart_ok = !require_depart || (dep_mx >= kCrossMinDepartDistM);
            const bool ok = (dest_reach >= kCrossMinDestReachM) && depart_ok &&
                            ((orig_reach + dest_reach) >= kCrossMinSpanM);
            if (!ok) {
                ESP_LOGD(kTag,
                         "shadow pulse rejected by reach gate (orig=%.2f dest=%.2f span=%.2f dep=%.2f peak=%.1fdB)",
                         orig_reach, dest_reach, orig_reach + dest_reach, dep_mx, p.peak_sh);
            }
            return ok;
        };

        if (n_frames >= 2) {
            const float score = (den > 1e-6F) ? (num / den) : 0.0F;
            if (std::fabs(score) >= kShadowXvScoreMin) {
                const bool neg_to_pos = (score > 0.0F);
                if (check_crossing_reach(neg_to_pos, true)) {
                    record_crossing(neg_to_pos, now_ms, "0x0E02_shadow",
                                    -1, score, p.peak_sh, p.peak_sh, mult);
                }
            } else {
                ESP_LOGD(kTag, "shadow pulse rejected (xv=%.2f frames=%u peak=%.1fdB)",
                         score, static_cast<unsigned>(n_frames), p.peak_sh);
            }
        } else {
            // Fallback when point-cloud Doppler velocity is unavailable
            const int64_t x_start = p.peak_ms - 650;
            const int64_t x_end = p.peak_ms + 500;
            float sum_t = 0.0F;
            float sum_x = 0.0F;
            float min_x = 1e9F;
            float max_x = -1e9F;
            size_t cnt = 0;
            for (size_t k = 0; k < kDirHistorySize; ++k) {
                const x_sample_t &s = s_x_hist[k];
                if (s.ts_ms > 0 && s.ts_ms >= x_start && s.ts_ms <= x_end) {
                    const float t_s = static_cast<float>(s.ts_ms - p.peak_ms) * 0.001F;
                    sum_t += t_s;
                    sum_x += s.med_x;
                    min_x = std::min(min_x, s.med_x);
                    max_x = std::max(max_x, s.med_x);
                    ++cnt;
                }
            }
            if (cnt >= 2) {
                const float mt = sum_t / static_cast<float>(cnt);
                const float mx = sum_x / static_cast<float>(cnt);
                float cov = 0.0F;
                float var = 0.0F;
                for (size_t k = 0; k < kDirHistorySize; ++k) {
                    const x_sample_t &s = s_x_hist[k];
                    if (s.ts_ms > 0 && s.ts_ms >= x_start && s.ts_ms <= x_end) {
                        const float dt = static_cast<float>(s.ts_ms - p.peak_ms) * 0.001F - mt;
                        cov += dt * (s.med_x - mx);
                        var += dt * dt;
                    }
                }
                const float slope = (var > 1e-6F) ? (cov / var) : 0.0F;
                const float span = max_x - min_x;
                if (std::fabs(slope) >= 0.15F && span >= 0.35F) {
                    const bool neg_to_pos = (slope > 0.0F);
                    if (check_crossing_reach(neg_to_pos, false)) {
                        record_crossing(neg_to_pos, now_ms, "0x0E02_shadow_x",
                                        -1, slope, span, p.peak_sh, mult);
                    }
                } else {
                    ESP_LOGD(kTag, "shadow pulse rejected (slope=%.2f span=%.2f n=%u peak=%.1fdB)",
                             slope, span, static_cast<unsigned>(cnt), p.peak_sh);
                }
            } else {
                ESP_LOGD(kTag, "shadow pulse rejected (insufficient direction data, peak=%.1fdB)",
                         p.peak_sh);
            }
        }
        p.active = false;
    }
    (void)cfg;
}

float pulse_area_db_s(const pulse_sample_t *samples, size_t lo, size_t hi)
{
    float area = 0.0F;
    for (size_t i = lo; i < hi; ++i) {
        float dt_s = 0.066F;
        if (i > lo) {
            dt_s = std::clamp(static_cast<float>(samples[i].ts_ms - samples[i - 1].ts_ms) * 0.001F,
                              0.020F, 0.150F);
        }
        area += samples[i].sh_db * dt_s;
    }
    return area;
}

void pulse_excess_and_shadow_area(const pulse_sample_t *samples, size_t lo, size_t hi,
                                  float floor_db, float cap_db,
                                  float *out_ex_area, float *out_sh_area)
{
    float ex_area = 0.0F;
    float sh_area = 0.0F;
    for (size_t i = lo; i < hi; ++i) {
        float dt_s = 0.066F;
        if (i > lo) {
            dt_s = std::clamp(static_cast<float>(samples[i].ts_ms - samples[i - 1].ts_ms) * 0.001F,
                              0.020F, 0.150F);
        }
        const float ex = std::max(0.0F, std::min(samples[i].lin_db, cap_db) - floor_db);
        ex_area += ex * dt_s;
        sh_area += samples[i].aux_sh_db * dt_s;
    }
    *out_ex_area = ex_area;
    *out_sh_area = sh_area;
}

void split_and_enqueue_pulse(const pulse_sample_t *samples, size_t lo, size_t hi,
                             float sh_on, float sh_peak_min, int depth, bool from_door_body)
{
    if (hi <= lo) {
        return;
    }
    const size_t n = hi - lo;
    const int64_t dur_ms = samples[hi - 1].ts_ms - samples[lo].ts_ms;
    const float area = pulse_area_db_s(samples, lo, hi);

    if (!from_door_body && depth < kSplitMaxDepth && dur_ms >= kSplitMinDurMs &&
        area >= kSplitMinAreaDbS && n >= kSplitMinSamples) {
        size_t best_v = 0;
        float best_prom = -1.0F;
        for (size_t v = lo + 2; v + 2 < hi; ++v) {
            size_t l_max_i = lo;
            for (size_t k = lo + 1; k < v; ++k) {
                if (samples[k].sh_db > samples[l_max_i].sh_db) {
                    l_max_i = k;
                }
            }
            size_t r_max_i = v + 1;
            for (size_t k = v + 2; k < hi; ++k) {
                if (samples[k].sh_db > samples[r_max_i].sh_db) {
                    r_max_i = k;
                }
            }
            const float l_pk = samples[l_max_i].sh_db;
            const float r_pk = samples[r_max_i].sh_db;
            const float val = samples[v].sh_db;
            const float min_pk = std::min(l_pk, r_pk);
            const float prom = min_pk - val;
            const int64_t dt_pk = samples[r_max_i].ts_ms - samples[l_max_i].ts_ms;
            if (min_pk >= sh_peak_min && prom >= kSplitMinPromDb &&
                val <= kSplitMaxValleyRatio * min_pk && dt_pk >= kSplitMinPeakGapMs) {
                const size_t l_cnt = (v + 1) - lo;
                const size_t r_cnt = hi - v;
                const float l_area = pulse_area_db_s(samples, lo, v + 1);
                const float r_area = pulse_area_db_s(samples, v, hi);
                if (l_cnt >= kSplitHalfMinSamples && r_cnt >= kSplitHalfMinSamples &&
                    l_area >= kSplitHalfMinAreaDbS && r_area >= kSplitHalfMinAreaDbS) {
                    if (prom > best_prom) {
                        best_prom = prom;
                        best_v = v;
                    }
                }
            }
        }
        if (best_prom >= kSplitMinPromDb) {
            ESP_LOGD(kTag,
                     "shadow pulse split at v=%u (dur=%" PRId64 "ms area=%.2f prom=%.1fdB depth=%d)",
                     static_cast<unsigned>(best_v - lo), dur_ms, area, best_prom, depth);
            split_and_enqueue_pulse(samples, lo, best_v + 1, sh_on, sh_peak_min, depth + 1,
                                    from_door_body);
            split_and_enqueue_pulse(samples, best_v, hi, sh_on, sh_peak_min, depth + 1,
                                    from_door_body);
            return;
        }
    }

    size_t peak_idx = lo;
    float peak_sh = samples[lo].sh_db;
    float sum_sh = 0.0F;
    size_t n_ge_on = 0;
    size_t ge18_cnt = 0;
    for (size_t i = lo; i < hi; ++i) {
        const float v = samples[i].sh_db;
        sum_sh += v;
        if (v > peak_sh) {
            peak_sh = v;
            peak_idx = i;
        }
        if (v >= sh_on) {
            ++n_ge_on;
        }
        if (v >= kSideBySideDeepFrameDb) {
            ++ge18_cnt;
        }
    }
    if (peak_sh >= sh_peak_min && (n_ge_on >= kShadowMinFramesOn || area >= kShadowMinAreaDbS)) {
        const float mean_sh = sum_sh / static_cast<float>(n);
        uint8_t multiplicity = 1;
        if (!from_door_body) {
            const bool deep_blockage =
                (peak_sh >= kSideBySidePeakMinDb) &&
                (ge18_cnt >= kSideBySideMinDeepFrames || mean_sh >= kSideBySideMinMeanDb);
            if (deep_blockage && area >= kSideBySideMinAreaDbS) {
                const long est = std::lround(area / kSideBySideAreaPerPersonDbS);
                multiplicity = static_cast<uint8_t>(
                    std::clamp<long>(est, 2L, static_cast<long>(kSideBySideMaxPeople)));
                ESP_LOGD(kTag,
                         "deep side-by-side shadow pulse: mult=%u (area=%.2f max=%.1fdB mean=%.1fdB ge18=%u)",
                         static_cast<unsigned>(multiplicity), area, peak_sh, mean_sh,
                         static_cast<unsigned>(ge18_cnt));
            }
        } else if (peak_sh >= kDoorBodyMultiMinPeakDb && area >= kDoorBodyMultiMinAreaDbS) {
            const long est = std::lround(area / kBodyAreaPerPersonDbS);
            multiplicity = static_cast<uint8_t>(
                std::clamp<long>(est, 2L, static_cast<long>(kSideBySideMaxPeople)));
            ESP_LOGD(kTag,
                     "door-body multi pulse: mult=%u (area=%.2f max=%.1fdB mean=%.1fdB)",
                     static_cast<unsigned>(multiplicity), area, peak_sh, mean_sh);
        }
        enqueue_pending_pulse(samples[lo].ts_ms, samples[peak_idx].ts_ms, samples[hi - 1].ts_ms,
                              peak_sh, area, multiplicity, s_cur_weak_floor, from_door_body);
    }
}

void emotion_radar_counter_on_fft(const float *fft_db, size_t bins, int64_t now_ms)
{
    if (!s_initialized || fft_db == nullptr || bins <= kFftMinBin) {
        return;
    }
    emotion_radar_counter_config_t cfg;
    emotion_radar_counter_roi_t roi;
    bool clear_shadow = false;
    portENTER_CRITICAL(&s_counter_lock);
    cfg = s_cfg;
    roi = s_roi;
    if (s_shadow_reset_pending) {
        s_shadow_reset_pending = false;
        clear_shadow = true;
    }
    portEXIT_CRITICAL(&s_counter_lock);
    if (clear_shadow) {
        std::memset(s_pending_pulses, 0, sizeof(s_pending_pulses));
        s_in_pulse = false;
        s_low_cnt = 0;
        s_pulse_sample_cnt = 0;
        s_last_bidir_end_ms = 0;
        s_static_quiet_since_ms = 0;
        s_door_mode_until_ms = 0;
        s_in_door_mode = false;
        s_in_body_primary_mode = false;
    }
    if (!cfg.enabled) {
        return;
    }

    const size_t n_bins = std::min<size_t>(bins, EMOTION_RADAR_RANGE_FFT_BINS);
    const size_t pos_end_bin = std::min<size_t>(n_bins, kFftMaxBin);
    const bool doorway_quiet =
        ((now_ms - s_last_target_seen_ms) > 1500) && ((now_ms - s_last_pc_active_ms) > 1500);

    size_t far_pk_i = kShadowSearchMinBin;
    float far_pk_v = -1000.0F;
    if (s_bg_samples > 0) {
        for (size_t b = kShadowSearchMinBin; b < n_bins; ++b) {
            if (std::isfinite(s_fft_bg[b]) && s_fft_bg[b] > far_pk_v) {
                far_pk_v = s_fft_bg[b];
                far_pk_i = b;
            }
        }
    }
    size_t bp_lo = kBodyPrimMinBin;
    if (s_bg_samples > 0 && far_pk_v >= kShadowBgThresholdDb) {
        if (far_pk_i > kBodyPrimRefFloorHighBin) {
            bp_lo = std::min(kBodyPrimMaxAdaptBin,
                             kBodyPrimMinBin + (far_pk_i - kBodyPrimRefFloorHighBin));
        } else if (far_pk_i < kBodyPrimRefFloorLowBin) {
            const size_t down = kBodyPrimRefFloorLowBin - far_pk_i;
            bp_lo = (kBodyPrimMinBin > down + kBodyPrimMinAdaptBin)
                        ? (kBodyPrimMinBin - down)
                        : kBodyPrimMinAdaptBin;
        }
    }
    const size_t bp_hi = std::min(n_bins, bp_lo + kBodyPrimBandBins);
    const float center_bin =
        static_cast<float>(bp_lo) + 0.5F * static_cast<float>(kBodyPrimBandBins - 1);
    const float lin_floor =
        kBodyPrimLinFloorDb - kBodyPrimRangeLossDb * std::log10(center_bin / kBodyPrimRefCenterBin);

    float delta_sum = 0.0F;
    size_t delta_cnt = 0;
    float delta_body_sum = 0.0F;
    size_t delta_body_cnt = 0;
    if (s_has_prev_fft) {
        for (size_t b = kStaticDeltaMinBin; b < n_bins; ++b) {
            const float v = fft_db[b];
            if (!std::isfinite(v) || !std::isfinite(s_prev_fft[b])) {
                continue;
            }
            delta_sum += std::fabs(v - s_prev_fft[b]);
            ++delta_cnt;
        }
        for (size_t b = bp_lo; b < bp_hi; ++b) {
            const float v = fft_db[b];
            if (!std::isfinite(v) || !std::isfinite(s_prev_fft[b])) {
                continue;
            }
            delta_body_sum += std::fabs(v - s_prev_fft[b]);
            ++delta_body_cnt;
        }
    }
    for (size_t b = 0; b < n_bins; ++b) {
        if (std::isfinite(fft_db[b])) {
            s_prev_fft[b] = fft_db[b];
        }
    }
    s_has_prev_fft = true;
    const float mean_delta =
        (delta_cnt > 0) ? (delta_sum / static_cast<float>(delta_cnt)) : 100.0F;
    const float mean_delta_body =
        (delta_body_cnt > 0) ? (delta_body_sum / static_cast<float>(delta_body_cnt)) : 100.0F;
    if (s_bg_samples >= 15 && doorway_quiet &&
        mean_delta < kStaticFrameDeltaMaxDb &&
        mean_delta_body < kStaticBodyFrameDeltaMaxDb) {
        if (s_static_quiet_since_ms == 0) {
            s_static_quiet_since_ms = now_ms;
        }
    } else {
        s_static_quiet_since_ms = 0;
    }
    const bool force_relearn_bg =
        (s_static_quiet_since_ms > 0) && ((now_ms - s_static_quiet_since_ms) >= kBgForceRelearnQuietMs);

    float cur_pos_gain = -1000.0F;
    float sh_sum = 0.0F;
    float door_body_sig = 0.0F;
    float body_prim_sig = 0.0F;
    float body_lin_sig = 0.0F;
    float far_pk_v_out = -1000.0F;
    size_t sh_cnt = 0;
    bool weak_floor = false;
    if (s_bg_samples > 0) {
        float bp_sum = 0.0F;
        float bp_lin_sum = 0.0F;
        size_t bp_cnt = 0;
        for (size_t b = bp_lo; b < bp_hi; ++b) {
            const float v = fft_db[b];
            if (!std::isfinite(v) || !std::isfinite(s_fft_bg[b])) {
                continue;
            }
            ++bp_cnt;
            if (v > s_fft_bg[b]) {
                bp_sum += (v - s_fft_bg[b]);
                const float dp = std::pow(10.0F, v * 0.1F) - std::pow(10.0F, s_fft_bg[b] * 0.1F);
                if (dp > 1.0F) {
                    const float lin_ex = std::max(0.0F, 10.0F * std::log10(dp) - lin_floor);
                    bp_lin_sum += std::min(lin_ex, kBodyPrimLinBinCapDb);
                }
            }
        }
        body_prim_sig = (bp_cnt > 0) ? (bp_sum / static_cast<float>(bp_cnt)) : 0.0F;
        body_lin_sig = (bp_cnt > 0) ? (bp_lin_sum / static_cast<float>(bp_cnt)) : 0.0F;
        for (size_t b = kFftMinBin; b < pos_end_bin; ++b) {
            const float v = fft_db[b];
            if (!std::isfinite(v)) {
                continue;
            }
            const float g = v - s_fft_bg[b];
            if (g > cur_pos_gain) {
                cur_pos_gain = g;
            }
        }

        far_pk_v_out = far_pk_v;

        size_t sh_lo = n_bins;
        size_t sh_hi = n_bins;
        float sh_thr = kShadowBgThresholdDb;
        if (far_pk_v >= kShadowStrongFloorPeakDb) {
            weak_floor = false;
            sh_lo = kShadowMinBin;
            sh_hi = n_bins;
            sh_thr = kShadowBgThresholdDb;
        } else if (far_pk_v >= kShadowBgThresholdDb) {
            weak_floor = true;
            sh_lo = std::max(kShadowSearchMinBin, (far_pk_i >= 5) ? (far_pk_i - 5) : 0);
            sh_hi = std::min(n_bins, far_pk_i + 4);
            sh_thr = std::max(kShadowWeakMinBgDb, far_pk_v - kShadowWeakPeakDropDb);
        }

        for (size_t b = sh_lo; b < sh_hi; ++b) {
            const float v = fft_db[b];
            if (!std::isfinite(v) || s_fft_bg[b] < sh_thr) {
                continue;
            }
            ++sh_cnt;
            if (s_fft_bg[b] > v) {
                sh_sum += (s_fft_bg[b] - v);
            }
        }

        if (s_bg_samples >= 15) {
            const size_t door_hi = std::min(n_bins, kDoorLeafMaxBin);
            size_t door_cand_cnt = 0;
            float door_drop_sum = 0.0F;
            for (size_t b = kDoorLeafMinBin; b < door_hi; ++b) {
                const float v = fft_db[b];
                if (!std::isfinite(v) || !std::isfinite(s_fft_bg[b]) ||
                    s_fft_bg[b] < kDoorLeafBgMinDb) {
                    continue;
                }
                ++door_cand_cnt;
                if (s_fft_bg[b] > v) {
                    door_drop_sum += (s_fft_bg[b] - v);
                }
            }
            const float door_drop = (door_cand_cnt >= kDoorLeafMinBins)
                                        ? (door_drop_sum / static_cast<float>(door_cand_cnt))
                                        : 0.0F;
            if (door_drop >= kDoorLeafDropDb) {
                s_door_mode_until_ms = now_ms + kDoorModeHoldMs;
            }

            const size_t rise_hi = std::min<size_t>(n_bins, 17);
            size_t rise_cnt = 0;
            float rise_sum = 0.0F;
            for (size_t b = 12; b < rise_hi; ++b) {
                const float v = fft_db[b];
                if (!std::isfinite(v) || !std::isfinite(s_fft_bg[b])) {
                    continue;
                }
                ++rise_cnt;
                if (v > s_fft_bg[b]) {
                    rise_sum += (v - s_fft_bg[b]);
                }
            }
            const float door_rise =
                (rise_cnt > 0) ? (rise_sum / static_cast<float>(rise_cnt)) : 0.0F;

            const size_t db_hi = std::min(n_bins, kDoorBodyMaxBin);
            size_t db_cnt = 0;
            float db_sum = 0.0F;
            for (size_t b = kDoorBodyMinBin; b < db_hi; ++b) {
                const float v = fft_db[b];
                if (!std::isfinite(v) || !std::isfinite(s_fft_bg[b])) {
                    continue;
                }
                ++db_cnt;
                if (v > s_fft_bg[b]) {
                    db_sum += (v - s_fft_bg[b]);
                }
            }
            door_body_sig = (db_cnt > 0) ? (db_sum / static_cast<float>(db_cnt)) : 0.0F;

            const size_t body_hi = std::min(n_bins, kBodyMaxBin);
            float body_sum = 0.0F;
            size_t body_cnt = 0;
            for (size_t b = kBodyMinBin; b < body_hi; ++b) {
                const float v = fft_db[b];
                if (!std::isfinite(v)) {
                    continue;
                }
                ++body_cnt;
                if (v > s_fft_bg[b]) {
                    body_sum += (v - s_fft_bg[b]);
                }
            }
            const float body_gain =
                (door_rise >= kDoorLeafRiseDb)
                    ? 0.0F
                    : ((body_cnt > 0) ? (body_sum / static_cast<float>(body_cnt)) : 0.0F);
            const size_t near_hi = std::min(n_bins, kBodyNearMaxBin);
            float near_sum = 0.0F;
            size_t near_cnt = 0;
            for (size_t b = kBodyNearMinBin; b < near_hi; ++b) {
                const float v = fft_db[b];
                if (!std::isfinite(v)) {
                    continue;
                }
                ++near_cnt;
                if (v > s_fft_bg[b]) {
                    near_sum += (v - s_fft_bg[b]);
                }
            }
            const float near_gain =
                (door_rise >= kDoorLeafRiseDb && s_door_mode_until_ms > 0 &&
                 now_ms <= s_door_mode_until_ms)
                    ? 0.0F
                    : ((near_cnt > 0) ? (near_sum / static_cast<float>(near_cnt)) : 0.0F);
            s_body_hist[s_body_head] = {now_ms, body_gain, near_gain};
            s_body_head = (s_body_head + 1) % kDirHistorySize;
        }
    }
    const bool now_door_mode =
        (s_bg_samples >= 15) && (s_door_mode_until_ms > 0) && (now_ms <= s_door_mode_until_ms);
    const bool now_body_primary =
        (!now_door_mode && s_bg_samples >= 15 && far_pk_v_out < kBodyPrimaryMaxFloorPeakDb);
    s_cur_weak_floor = weak_floor;
    const float raw_shadow = (sh_cnt >= kShadowMinBins) ? (sh_sum / static_cast<float>(sh_cnt)) : 0.0F;

    float max_gain = -1000.0F;
    for (size_t b = 0; b < n_bins; ++b) {
        const float v = fft_db[b];
        if (!std::isfinite(v)) {
            continue;
        }
        if (s_bg_samples == 0) {
            s_fft_bg[b] = v;
        } else if (s_bg_samples < 15) {
            s_fft_bg[b] = 0.80F * s_fft_bg[b] + 0.20F * v;
        } else if (force_relearn_bg) {
            s_fft_bg[b] = 0.80F * s_fft_bg[b] + 0.20F * v;
        } else if (!now_door_mode && doorway_quiet && cur_pos_gain < 6.0F &&
                   raw_shadow < 2.5F && body_prim_sig < 3.5F) {
            if (b >= kShadowSearchMinBin && v > s_fft_bg[b]) {
                s_fft_bg[b] = 0.90F * s_fft_bg[b] + 0.10F * v;
            } else {
                s_fft_bg[b] = 0.97F * s_fft_bg[b] + 0.03F * v;
            }
        }
        if (b >= kFftMinBin && b < pos_end_bin) {
            const float gain = v - s_fft_bg[b];
            if (gain > max_gain) {
                max_gain = gain;
            }
        }
    }
    if (s_bg_samples < UINT32_MAX) {
        ++s_bg_samples;
    }
    if (!std::isfinite(max_gain) || max_gain < -100.0F) {
        max_gain = 0.0F;
    }

    s_fft_seen = true;
    s_last_fft_ms = now_ms;
    s_latest_fft_gain = max_gain;
    s_fft_hist[s_fft_hist_head] = {now_ms, max_gain};
    s_fft_hist_head = (s_fft_hist_head + 1) % kFftHistorySize;

    s_shadow_mode_active = (cfg.fft_gate_db > 0.1F && s_bg_samples >= 15 &&
                            (sh_cnt >= kShadowMinBins || now_door_mode || s_in_door_mode ||
                             now_body_primary || s_in_body_primary_mode));

    if (force_relearn_bg && s_in_pulse) {
        s_in_pulse = false;
        s_low_cnt = 0;
        s_pulse_sample_cnt = 0;
    }

    if (s_shadow_mode_active) {
        const float door_sh_on = std::clamp(cfg.fft_gate_db, 3.0F, 20.0F);
        const float door_sh_peak_min = door_sh_on + 1.5F;

        auto finalize_body_primary_pulse = [&](size_t count) {
            if (count == 0) {
                return;
            }
            const int64_t dur_ms = s_pulse_samples[count - 1].ts_ms - s_pulse_samples[0].ts_ms;
            const float raw_area = pulse_area_db_s(s_pulse_samples, 0, count);
            float ex_area = 0.0F;
            float sh_area = 0.0F;
            pulse_excess_and_shadow_area(s_pulse_samples, 0, count,
                                         kBodyPrimExcessFloorDb, kBodyPrimExcessCapDb,
                                         &ex_area, &sh_area);
            size_t peak_idx = 0;
            float peak_v = s_pulse_samples[0].sh_db;
            size_t n_ge_on = 0;
            for (size_t i = 0; i < count; ++i) {
                const float sv = s_pulse_samples[i].sh_db;
                if (sv > peak_v) {
                    peak_v = sv;
                    peak_idx = i;
                }
                if (sv >= kBodyPrimOnDb) {
                    ++n_ge_on;
                }
            }
            if (peak_v >= kBodyPrimPeakMinDb && raw_area >= kBodyPrimMinAreaDbS &&
                dur_ms >= kBodyPrimMinDurMs && n_ge_on >= kBodyPrimMinFramesOn) {
                enqueue_pending_pulse(s_pulse_samples[0].ts_ms, s_pulse_samples[peak_idx].ts_ms,
                                      s_pulse_samples[count - 1].ts_ms, peak_v, ex_area, 1U,
                                      true, false, true, sh_area);
            }
        };

        if (now_body_primary != s_in_body_primary_mode) {
            if (s_in_body_primary_mode && s_in_pulse && s_pulse_sample_cnt > 0) {
                finalize_body_primary_pulse(s_pulse_sample_cnt);
            }
            s_in_pulse = false;
            s_low_cnt = 0;
            s_pulse_sample_cnt = 0;
            s_in_body_primary_mode = now_body_primary;
        }

        if (s_in_body_primary_mode) {
            s_in_door_mode = false;
            if (!s_in_pulse) {
                if (body_prim_sig >= kBodyPrimOnDb) {
                    s_in_pulse = true;
                    s_low_cnt = 0;
                    s_pulse_sample_cnt = 0;
                    s_pulse_samples[s_pulse_sample_cnt++] = {now_ms, body_prim_sig, raw_shadow,
                                                             body_lin_sig};
                }
            } else {
                if (s_pulse_sample_cnt < kPulseSampleMax) {
                    s_pulse_samples[s_pulse_sample_cnt++] = {now_ms, body_prim_sig, raw_shadow,
                                                             body_lin_sig};
                }
                if (body_prim_sig <= kBodyPrimOffDb) {
                    ++s_low_cnt;
                    if (s_low_cnt >= 2) {
                        const size_t valid_n =
                            (s_pulse_sample_cnt > s_low_cnt) ? (s_pulse_sample_cnt - s_low_cnt) : 0;
                        finalize_body_primary_pulse(valid_n);
                        s_in_pulse = false;
                        s_low_cnt = 0;
                        s_pulse_sample_cnt = 0;
                    }
                } else {
                    s_low_cnt = 0;
                    if (s_pulse_sample_cnt == kPulseSampleMax) {
                        finalize_body_primary_pulse(s_pulse_sample_cnt);
                        s_in_pulse = false;
                        s_low_cnt = 0;
                        s_pulse_sample_cnt = 0;
                    }
                }
            }
            finalize_pending_pulses(now_ms, cfg, roi);
        } else {
            if (now_door_mode && !s_in_door_mode) {
                s_in_pulse = false;
                s_low_cnt = 0;
                s_pulse_sample_cnt = 0;
                for (size_t i = 0; i < kPendingPulseMax; ++i) {
                    if (s_pending_pulses[i].active && !s_pending_pulses[i].from_door_body &&
                        !s_pending_pulses[i].from_body_primary &&
                        s_pending_pulses[i].end_ms >= (now_ms - kDoorAbortRecentPulseMs)) {
                        s_pending_pulses[i].active = false;
                    }
                }
            } else if (!now_door_mode && s_in_door_mode) {
                if (s_in_pulse && s_pulse_sample_cnt > 0) {
                    split_and_enqueue_pulse(s_pulse_samples, 0, s_pulse_sample_cnt, door_sh_on,
                                            door_sh_peak_min, 0, true);
                }
                s_in_pulse = false;
                s_low_cnt = 0;
                s_pulse_sample_cnt = 0;
            }
            s_in_door_mode = now_door_mode;

            const bool use_weak_thresh = (!s_in_door_mode && weak_floor);
            const float sh_on = use_weak_thresh
                                    ? std::clamp(cfg.fft_gate_db - 0.5F, 3.0F, 20.0F)
                                    : door_sh_on;
            const float sh_off = 0.60F * sh_on;
            const float sh_peak_min = use_weak_thresh ? (sh_on + 1.3F) : door_sh_peak_min;

            const float pulse_sig = s_in_door_mode ? door_body_sig : raw_shadow;

            if (!s_in_pulse) {
                if (pulse_sig >= sh_on) {
                    s_in_pulse = true;
                    s_low_cnt = 0;
                    s_pulse_sample_cnt = 0;
                    s_pulse_samples[s_pulse_sample_cnt++] = {now_ms, pulse_sig, 0.0F, 0.0F};
                }
            } else {
                if (s_pulse_sample_cnt < kPulseSampleMax) {
                    s_pulse_samples[s_pulse_sample_cnt++] = {now_ms, pulse_sig, 0.0F, 0.0F};
                }
                if (pulse_sig <= sh_off) {
                    ++s_low_cnt;
                    if (s_low_cnt >= 2) {
                        const size_t valid_n =
                            (s_pulse_sample_cnt > s_low_cnt) ? (s_pulse_sample_cnt - s_low_cnt) : 0;
                        split_and_enqueue_pulse(s_pulse_samples, 0, valid_n, sh_on, sh_peak_min, 0,
                                                s_in_door_mode);
                        s_in_pulse = false;
                        s_low_cnt = 0;
                        s_pulse_sample_cnt = 0;
                    }
                } else {
                    s_low_cnt = 0;
                    if (s_pulse_sample_cnt == kPulseSampleMax) {
                        split_and_enqueue_pulse(s_pulse_samples, 0, s_pulse_sample_cnt, sh_on,
                                                sh_peak_min, 0, s_in_door_mode);
                        s_in_pulse = false;
                        s_low_cnt = 0;
                        s_pulse_sample_cnt = 0;
                    }
                }
            }
            finalize_pending_pulses(now_ms, cfg, roi);
        }
    } else {
        s_in_door_mode = false;
        s_in_body_primary_mode = false;
        s_in_pulse = false;
        s_low_cnt = 0;
        s_pulse_sample_cnt = 0;
    }

    const bool gate_active = (cfg.fft_gate_db <= 0.1F) || (s_bg_samples < 10) || (max_gain >= cfg.fft_gate_db);
    portENTER_CRITICAL(&s_counter_lock);
    s_state.fft_peak_gain_db = max_gain;
    s_state.fft_gate_active = gate_active;
    portEXIT_CRITICAL(&s_counter_lock);
}

void emotion_radar_counter_on_point_cloud(const emotion_radar_cloud_point_t *points,
                                          size_t count, int64_t now_ms)
{
    if (!s_initialized) {
        return;
    }
    emotion_radar_counter_config_t cfg;
    emotion_radar_counter_roi_t roi;
    portENTER_CRITICAL(&s_counter_lock);
    cfg = s_cfg;
    roi = s_roi;
    portEXIT_CRITICAL(&s_counter_lock);
    if (!cfg.enabled) {
        return;
    }

    const float pc_y_max = std::min(cfg.door_y_max_m, kPointCloudMaxY);
    size_t valid_pts = 0;
    float xv_sum = 0.0F;
    float xv_weight = 0.0F;
    float pos_xv = 0.0F;
    float neg_xv = 0.0F;
    bool post_pos_recede = false;
    bool post_neg_recede = false;
    bool pre_pos_approach = false;
    bool pre_neg_approach = false;
    float post_pos_max_x = 0.0F;
    float post_neg_max_x = 0.0F;
    float max_abs_v = 0.0F;
    float abs_v_sum = 0.0F;
    uint16_t abs_v_cnt = 0;
    if (points != nullptr) {
        for (size_t i = 0; i < count && valid_pts < EMOTION_RADAR_MAX_POINTS; ++i) {
            const auto &pt = points[i];
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
                continue;
            }
            const float px = pt.x - cfg.door_x_center_m;
            if (std::fabs(px) > kShadowDirMaxAbsX ||
                pt.y < cfg.door_y_min_m || pt.y > pc_y_max ||
                pt.z < cfg.door_z_min_m || pt.z > cfg.door_z_max_m ||
                !in_roi_mask(pt.x, pt.z, roi)) {
                continue;
            }
            const float vel = std::isfinite(pt.velocity) ? pt.velocity : 0.0F;
            const float abs_v = std::fabs(vel);
            if (abs_v > max_abs_v) {
                max_abs_v = abs_v;
            }
            if (abs_v >= 0.25F) {
                abs_v_sum += abs_v;
                ++abs_v_cnt;
            }
            if (std::fabs(px) >= kShadowDirMinAbsX && abs_v >= kShadowDirMinAbsV) {
                const float w = 1.0F / (0.5F + std::fabs(px));
                const float xv = w * (px * vel);
                xv_sum += xv;
                xv_weight += w;
                if (xv > 0.0F) {
                    pos_xv += xv;
                } else {
                    neg_xv += -xv;
                }
                if (px >= kBidirDepartMinAbsX && vel >= kBidirDepartMinV) {
                    post_pos_recede = true;
                    post_pos_max_x = std::max(post_pos_max_x, px);
                } else if (px <= -kBidirDepartMinAbsX && vel >= kBidirDepartMinV) {
                    post_neg_recede = true;
                    post_neg_max_x = std::max(post_neg_max_x, -px);
                }
                if (px >= kBidirApproachMinAbsX && vel <= -kBidirApproachMinNegV) {
                    pre_pos_approach = true;
                } else if (px <= -kBidirApproachMinAbsX && vel <= -kBidirApproachMinNegV) {
                    pre_neg_approach = true;
                }
            }
            s_sorted_pts[valid_pts++] = {pt.x, pt.y, pt.z, abs_v};
        }
    }

    if (valid_pts >= 2 && (xv_weight > 0.0F || abs_v_cnt > 0)) {
        push_xv_sample(now_ms, xv_sum, xv_weight, pos_xv, neg_xv,
                       post_pos_recede, post_neg_recede,
                       pre_pos_approach, pre_neg_approach,
                       post_pos_max_x, post_neg_max_x,
                       abs_v_sum, abs_v_cnt);
    }

    size_t obs_count = 0;
    bool has_active_motion = (valid_pts >= 2 && (max_abs_v > kMinMotionVelocityMps || valid_pts >= 5));
    if (valid_pts >= 2) {
        std::sort(s_sorted_pts, s_sorted_pts + valid_pts,
                  [](const filtered_pt_t &a, const filtered_pt_t &b) { return a.x < b.x; });
        for (size_t i = 0; i < valid_pts; ++i) {
            s_z_scratch[i] = s_sorted_pts[i].z;
        }
        const size_t mid = valid_pts / 2;
        std::nth_element(s_z_scratch, s_z_scratch + mid, s_z_scratch + valid_pts);
        push_x_sample(now_ms, s_sorted_pts[mid].x,
                      s_sorted_pts[0].x, s_sorted_pts[valid_pts - 1].x,
                      s_z_scratch[mid]);

        if (!s_shadow_mode_active) {
            size_t start = 0;
            while (start < valid_pts && obs_count < kMaxObsPerFrame) {
                float sx = s_sorted_pts[start].x;
                float sy = s_sorted_pts[start].y;
                float sz = s_sorted_pts[start].z;
                float max_v = s_sorted_pts[start].abs_v;
                float prev_x = s_sorted_pts[start].x;
                size_t cnt = 1;
                size_t end = start + 1;
                while (end < valid_pts && (s_sorted_pts[end].x - prev_x) <= kClusterGapX) {
                    sx += s_sorted_pts[end].x;
                    sy += s_sorted_pts[end].y;
                    sz += s_sorted_pts[end].z;
                    max_v = std::max(max_v, s_sorted_pts[end].abs_v);
                    prev_x = s_sorted_pts[end].x;
                    ++cnt;
                    ++end;
                }
                if (cnt >= 2) {
                    if (max_v > kMinMotionVelocityMps || cnt >= 5) {
                        has_active_motion = true;
                    }
                    s_obs_buf[obs_count++] = {
                        sx / static_cast<float>(cnt),
                        sy / static_cast<float>(cnt),
                        sz / static_cast<float>(cnt),
                        max_v,
                        -1,
                        false,
                    };
                }
                start = end;
            }
        }
    }

    if (has_active_motion) {
        s_last_pc_active_ms = now_ms;
    }

    if (!s_shadow_mode_active) {
        process_observations(s_obs_buf, obs_count, now_ms, cfg);
    }
}

void emotion_radar_counter_on_targets(const emotion_radar_raw_target_t *targets,
                                      size_t count, int64_t now_ms)
{
    if (!s_initialized) {
        return;
    }
    emotion_radar_counter_config_t cfg;
    emotion_radar_counter_roi_t roi;
    portENTER_CRITICAL(&s_counter_lock);
    cfg = s_cfg;
    roi = s_roi;
    portEXIT_CRITICAL(&s_counter_lock);
    if (!cfg.enabled) {
        return;
    }

    size_t obs_count = 0;
    float xv_sum = 0.0F;
    float xv_weight = 0.0F;
    float pos_xv = 0.0F;
    float neg_xv = 0.0F;
    bool post_pos_recede = false;
    bool post_neg_recede = false;
    bool pre_pos_approach = false;
    bool pre_neg_approach = false;
    float post_pos_max_x = 0.0F;
    float post_neg_max_x = 0.0F;
    float best_x = 0.0F;
    float best_z = 0.0F;
    float best_dx = 1e9F;
    float min_tx = 9.0F;
    float max_tx = -9.0F;
    float abs_v_sum = 0.0F;
    uint16_t abs_v_cnt = 0;
    if (targets != nullptr) {
        for (size_t i = 0; i < count && obs_count < kMaxObsPerFrame; ++i) {
            const auto &tg = targets[i];
            if (!std::isfinite(tg.x) || !in_spatial_gate(tg.y, tg.z, cfg) ||
                !in_roi_mask(tg.x, tg.z, roi)) {
                continue;
            }
            const float px = tg.x - cfg.door_x_center_m;
            const float vel = std::isfinite(tg.velocity) ? tg.velocity : 0.0F;
            const float abs_v = std::fabs(vel);
            if (std::fabs(px) <= kShadowDirMaxAbsX) {
                min_tx = std::min(min_tx, tg.x);
                max_tx = std::max(max_tx, tg.x);
                if (abs_v >= 0.25F) {
                    abs_v_sum += abs_v;
                    ++abs_v_cnt;
                }
                if (std::fabs(px) >= kShadowDirMinAbsX && abs_v >= kShadowDirMinAbsV) {
                    const float w = 1.0F / (0.5F + std::fabs(px));
                    const float xv = w * (px * vel);
                    xv_sum += xv;
                    xv_weight += w;
                    if (xv > 0.0F) {
                        pos_xv += xv;
                    } else {
                        neg_xv += -xv;
                    }
                    if (px >= kBidirDepartMinAbsX && vel >= kBidirDepartMinV) {
                        post_pos_recede = true;
                        post_pos_max_x = std::max(post_pos_max_x, px);
                    } else if (px <= -kBidirDepartMinAbsX && vel >= kBidirDepartMinV) {
                        post_neg_recede = true;
                        post_neg_max_x = std::max(post_neg_max_x, -px);
                    }
                    if (px >= kBidirApproachMinAbsX && vel <= -kBidirApproachMinNegV) {
                        pre_pos_approach = true;
                    } else if (px <= -kBidirApproachMinAbsX && vel <= -kBidirApproachMinNegV) {
                        pre_neg_approach = true;
                    }
                }
                if (std::fabs(px) < best_dx) {
                    best_dx = std::fabs(px);
                    best_x = tg.x;
                    best_z = std::isfinite(tg.z) ? tg.z : 0.0F;
                }
            }
            s_obs_buf[obs_count++] = {
                tg.x,
                tg.y,
                tg.z,
                std::max(abs_v, kMinMotionVelocityMps),
                tg.track_id,
                true,
            };
        }
    }

    if (obs_count > 0) {
        s_last_target_seen_ms = now_ms;
        if (xv_weight > 0.0F || abs_v_cnt > 0) {
            push_xv_sample(now_ms, xv_sum, xv_weight, pos_xv, neg_xv,
                           post_pos_recede, post_neg_recede,
                           pre_pos_approach, pre_neg_approach,
                           post_pos_max_x, post_neg_max_x,
                           abs_v_sum, abs_v_cnt);
        }
        if (best_dx < 1e8F) {
            push_x_sample(now_ms, best_x, min_tx, max_tx, best_z);
        }
    }

    if (!s_shadow_mode_active) {
        process_observations(s_obs_buf, obs_count, now_ms, cfg);
    }
}

extern "C" esp_err_t emotion_radar_counter_get_config(emotion_radar_counter_config_t *config)
{
    if (config == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_counter_lock);
    *config = s_initialized ? s_cfg : default_config();
    portEXIT_CRITICAL(&s_counter_lock);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_counter_set_config(const emotion_radar_counter_config_t *config)
{
    if (config == nullptr || !valid_config(*config)) {
        return ESP_ERR_INVALID_ARG;
    }
    counter_cfg_record_t rec = {};
    rec.magic = kCfgMagic;
    rec.cfg = *config;
    rec.crc32 = calc_crc32(&rec, offsetof(counter_cfg_record_t, crc32));

    if (s_nvs_mutex != nullptr) {
        xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    }
    const esp_err_t err = emotion_nvs_set_blob(
        EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_COUNTER_CFG, &rec, sizeof(rec));
    if (s_nvs_mutex != nullptr) {
        xSemaphoreGive(s_nvs_mutex);
    }
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "failed to save counter config: %s", esp_err_to_name(err));
        return err;
    }

    portENTER_CRITICAL(&s_counter_lock);
    s_cfg = *config;
    portEXIT_CRITICAL(&s_counter_lock);
    ESP_LOGI(kTag, "counter config saved: invert_x=%s center=%.2f L=%.2f fft_gate=%.1fdB",
             config->invert_x ? "true" : "false",
             config->door_x_center_m, config->hysteresis_half_m, config->fft_gate_db);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_counter_get_roi(emotion_radar_counter_roi_t *roi)
{
    if (roi == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_counter_lock);
    *roi = s_initialized ? s_roi : default_roi();
    portEXIT_CRITICAL(&s_counter_lock);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_counter_set_roi(const emotion_radar_counter_roi_t *roi)
{
    if (roi == nullptr || !valid_roi(*roi)) {
        return ESP_ERR_INVALID_ARG;
    }
    emotion_radar_counter_roi_t clean = *roi;
    for (size_t i = 0; i < EMOTION_RADAR_COUNTER_ROI_ROWS; ++i) {
        clean.rows[i] &= kRoiRowMask;
    }
    counter_roi_record_t rec = {};
    rec.magic = kRoiMagic;
    rec.roi = clean;
    rec.crc32 = calc_crc32(&rec, offsetof(counter_roi_record_t, crc32));

    if (s_nvs_mutex != nullptr) {
        xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    }
    const esp_err_t err = emotion_nvs_set_blob(
        EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_COUNTER_ROI, &rec, sizeof(rec));
    if (s_nvs_mutex != nullptr) {
        xSemaphoreGive(s_nvs_mutex);
    }
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "failed to save counter ROI: %s", esp_err_to_name(err));
        return err;
    }

    portENTER_CRITICAL(&s_counter_lock);
    s_roi = clean;
    portEXIT_CRITICAL(&s_counter_lock);
    ESP_LOGI(kTag, "counter ROI saved: enabled=%s x=[%.2f,%.2f] z=[%.2f,%.2f]",
             clean.enabled ? "true" : "false",
             clean.x_min_m, clean.x_max_m, clean.z_min_m, clean.z_max_m);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_counter_get_state(emotion_radar_counter_state_t *state)
{
    if (state == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_counter_lock);
    *state = s_state;
    portEXIT_CRITICAL(&s_counter_lock);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_counter_flush_nvs(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }
    counter_val_record_t rec = {};
    bool need_write = false;

    portENTER_CRITICAL(&s_counter_lock);
    if (s_dirty &&
        (s_state.enter_count != s_last_saved_enter || s_state.exit_count != s_last_saved_exit ||
         s_last_saved_enter != 0 || s_last_saved_exit != 0 || s_state.seq > 0)) {
        need_write = true;
        rec.magic = kValMagic;
        rec.reset_epoch = s_reset_epoch;
        rec.enter_count = s_state.enter_count;
        rec.exit_count = s_state.exit_count;
        rec.seq = s_state.seq;
        rec.crc32 = calc_crc32(&rec, offsetof(counter_val_record_t, crc32));
    } else {
        s_dirty = false;
    }
    portEXIT_CRITICAL(&s_counter_lock);

    if (!need_write) {
        return ESP_OK;
    }

    if (s_nvs_mutex != nullptr) {
        xSemaphoreTake(s_nvs_mutex, portMAX_DELAY);
    }
    const esp_err_t err = emotion_nvs_set_blob(
        EMOTION_NVS_NS_RADAR, EMOTION_NVS_KEY_RADAR_COUNTER_VAL, &rec, sizeof(rec));
    if (s_nvs_mutex != nullptr) {
        xSemaphoreGive(s_nvs_mutex);
    }
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "failed to flush counter to NVS: %s", esp_err_to_name(err));
        return err;
    }

    portENTER_CRITICAL(&s_counter_lock);
    s_last_saved_enter = rec.enter_count;
    s_last_saved_exit = rec.exit_count;
    if (s_state.seq == rec.seq) {
        s_dirty = false;
    } else {
        /* More crossings happened during NVS write; keep dirty and refresh anchor */
        s_first_dirty_ms = esp_timer_get_time() / 1000;
    }
    portEXIT_CRITICAL(&s_counter_lock);

    ESP_LOGI(kTag, "flushed people counter to NVS: enter=%" PRIu32 " exit=%" PRIu32,
             rec.enter_count, rec.exit_count);
    return ESP_OK;
}

extern "C" esp_err_t emotion_radar_counter_reset(void)
{
    portENTER_CRITICAL(&s_counter_lock);
    ++s_reset_epoch;
    if (s_reset_epoch == 0) {
        s_reset_epoch = 1;
    }
    s_state.enter_count = 0;
    s_state.exit_count = 0;
    s_state.net_count = 0;
    ++s_state.seq;
    s_dirty = true;
    s_shadow_reset_pending = true;
    const int64_t now_ms = esp_timer_get_time() / 1000;
    s_first_dirty_ms = now_ms;
    s_last_change_ms = now_ms;
    write_rtc_backup_locked();
    portEXIT_CRITICAL(&s_counter_lock);

    const esp_err_t err = emotion_radar_counter_flush_nvs();
    ESP_LOGI(kTag, "people counter reset (flush=%s)", esp_err_to_name(err));
    return err;
}

extern "C" void emotion_radar_counter_tick(void)
{
    if (!s_initialized) {
        return;
    }
    bool should_flush = false;
    const int64_t now_ms = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_counter_lock);
    if (s_dirty) {
        if ((now_ms - s_last_change_ms) >= kNvsQuietFlushMs ||
            (now_ms - s_first_dirty_ms) >= kNvsMaxDirtyMs) {
            should_flush = true;
        }
    }
    portEXIT_CRITICAL(&s_counter_lock);
    if (should_flush) {
        (void)emotion_radar_counter_flush_nvs();
    }
}
