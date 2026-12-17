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

constexpr int64_t kNvsQuietFlushMs = 10000;
constexpr int64_t kNvsMaxDirtyMs = 60000;

constexpr int64_t kTrackExpireMs = 250;
constexpr int64_t kStitchWindowMs = 800;
constexpr float kStitchMaxDistM = 0.75F;
constexpr int64_t kCountCooldownMs = 1000;
constexpr int64_t kFftPulseWindowMs = 1500;
constexpr size_t kFftHistorySize = 40;
constexpr size_t kFftMinBin = 2;
constexpr size_t kFftMaxBin = 48;

constexpr size_t kMaxTrackSlots = 16;
constexpr size_t kMaxStitchSlots = 8;
constexpr size_t kMaxVirtTracks = 8;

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
    int32_t track_id;
    cross_side_t origin_side;
    float x;
    float y;
    float z;
    float min_x;
    float max_x;
    int64_t first_ms;
    int64_t last_ms;
    int64_t counted_ms;
    uint32_t seen_frames;
};

struct stitch_slot_t {
    bool active;
    cross_side_t origin_side;
    float x;
    float y;
    float min_x;
    float max_x;
    int64_t first_ms;
    int64_t expired_ms;
    uint32_t seen_frames;
};

struct virt_track_t {
    bool active;
    cross_side_t origin_side;
    float x;
    float y;
    float min_x;
    float max_x;
    int64_t last_ms;
    uint32_t seen_frames;
};

struct fft_sample_t {
    int64_t ts_ms;
    float gain_db;
};

RTC_NOINIT_ATTR rtc_counter_backup_t s_rtc_backup;

portMUX_TYPE s_counter_lock = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t s_nvs_mutex = nullptr;
bool s_initialized = false;
bool s_shutdown_registered = false;

emotion_radar_counter_config_t s_cfg = {};
emotion_radar_counter_state_t s_state = {};
uint32_t s_reset_epoch = 1;

bool s_dirty = false;
int64_t s_first_dirty_ms = 0;
int64_t s_last_change_ms = 0;
uint32_t s_last_saved_enter = 0;
uint32_t s_last_saved_exit = 0;

/* Tracker & fusion states (owned exclusively by radar_task after init) */
track_slot_t s_tracks[kMaxTrackSlots] = {};
stitch_slot_t s_stitch[kMaxStitchSlots] = {};
virt_track_t s_virt[kMaxVirtTracks] = {};

float s_fft_bg[EMOTION_RADAR_RANGE_FFT_BINS] = {};
uint32_t s_bg_samples = 0;
bool s_fft_seen = false;
int64_t s_last_fft_ms = 0;
fft_sample_t s_fft_hist[kFftHistorySize] = {};
size_t s_fft_hist_head = 0;
float s_latest_fft_gain = 0.0F;

int64_t s_last_target_seen_ms = 0;
int64_t s_last_pc_active_ms = 0;
int64_t s_last_target_count_ms = 0;
int64_t s_last_virt_count_ms = 0;
size_t s_last_pc_points = 0;

emotion_radar_counter_config_t default_config()
{
    emotion_radar_counter_config_t cfg = {};
    cfg.enabled = true;
    cfg.invert_x = false;
    cfg.door_x_center_m = 0.0F;
    cfg.hysteresis_half_m = 0.30F;
    cfg.door_y_min_m = -3.0F;
    cfg.door_y_max_m = 6.0F;
    cfg.door_z_min_m = -3.0F;
    cfg.door_z_max_m = 6.0F;
    cfg.fft_gate_db = 5.0F;
    return cfg;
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
                     int32_t id, float x, float y, float fft_gain)
{
    bool is_enter = false;
    uint32_t enter_v = 0;
    uint32_t exit_v = 0;
    int32_t net_v = 0;

    portENTER_CRITICAL(&s_counter_lock);
    is_enter = s_cfg.invert_x ? !neg_to_pos : neg_to_pos;
    if (is_enter) {
        ++s_state.enter_count;
    } else {
        ++s_state.exit_count;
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
             "person %s (%s id=%" PRId32 " x=%.2f y=%.2f fft=%.1fdB) -> enter=%" PRIu32
             " exit=%" PRIu32 " net=%" PRId32,
             is_enter ? "ENTER" : "EXIT", source, id, x, y, fft_gain,
             enter_v, exit_v, net_v);
}

void add_to_stitch_pool(const track_slot_t &slot, int64_t now_ms)
{
    if (slot.origin_side != kSideNeg && slot.origin_side != kSidePos) {
        return;
    }
    size_t target_idx = 0;
    int64_t oldest = INT64_MAX;
    bool found_free = false;
    for (size_t i = 0; i < kMaxStitchSlots; ++i) {
        if (!s_stitch[i].active) {
            target_idx = i;
            found_free = true;
            break;
        }
        if (s_stitch[i].expired_ms < oldest) {
            oldest = s_stitch[i].expired_ms;
            target_idx = i;
        }
    }
    (void)found_free;
    s_stitch[target_idx].active = true;
    s_stitch[target_idx].origin_side = slot.origin_side;
    s_stitch[target_idx].x = slot.x;
    s_stitch[target_idx].y = slot.y;
    s_stitch[target_idx].min_x = slot.min_x;
    s_stitch[target_idx].max_x = slot.max_x;
    s_stitch[target_idx].first_ms = slot.first_ms;
    s_stitch[target_idx].expired_ms = now_ms;
    s_stitch[target_idx].seen_frames = slot.seen_frames;
}

bool consume_stitch_match(float x, float y, int64_t now_ms, stitch_slot_t *out)
{
    int best_idx = -1;
    float best_d2 = kStitchMaxDistM * kStitchMaxDistM;
    for (size_t i = 0; i < kMaxStitchSlots; ++i) {
        if (!s_stitch[i].active) {
            continue;
        }
        if ((now_ms - s_stitch[i].expired_ms) > kStitchWindowMs) {
            s_stitch[i].active = false;
            continue;
        }
        const float dx = x - s_stitch[i].x;
        const float dy = y - s_stitch[i].y;
        const float d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
            best_d2 = d2;
            best_idx = static_cast<int>(i);
        }
    }
    if (best_idx < 0) {
        return false;
    }
    *out = s_stitch[best_idx];
    s_stitch[best_idx].active = false;
    return true;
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

void emotion_radar_counter_on_fft(const float *fft_db, size_t bins, int64_t now_ms)
{
    if (!s_initialized || fft_db == nullptr || bins <= kFftMinBin) {
        return;
    }
    emotion_radar_counter_config_t cfg;
    portENTER_CRITICAL(&s_counter_lock);
    cfg = s_cfg;
    portEXIT_CRITICAL(&s_counter_lock);
    if (!cfg.enabled) {
        return;
    }

    const size_t end_bin = std::min<size_t>(bins, std::min<size_t>(kFftMaxBin, EMOTION_RADAR_RANGE_FFT_BINS));
    const bool doorway_quiet =
        ((now_ms - s_last_target_seen_ms) > 1500) && (s_last_pc_points < 3 || (now_ms - s_last_pc_active_ms) > 1500);

    float max_gain = -1000.0F;
    for (size_t b = kFftMinBin; b < end_bin; ++b) {
        const float v = fft_db[b];
        if (!std::isfinite(v)) {
            continue;
        }
        if (s_bg_samples == 0) {
            s_fft_bg[b] = v;
        } else if (s_bg_samples < 15) {
            s_fft_bg[b] = 0.80F * s_fft_bg[b] + 0.20F * v;
        } else if (doorway_quiet) {
            s_fft_bg[b] = 0.97F * s_fft_bg[b] + 0.03F * v;
        }
        const float gain = v - s_fft_bg[b];
        if (gain > max_gain) {
            max_gain = gain;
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
    portENTER_CRITICAL(&s_counter_lock);
    cfg = s_cfg;
    portEXIT_CRITICAL(&s_counter_lock);
    if (!cfg.enabled) {
        return;
    }

    struct pc_cluster_t {
        int32_t cid;
        float sx;
        float sy;
        float sz;
        uint16_t cnt;
    } clusters[12] = {};
    size_t cl_count = 0;
    size_t valid_pts = 0;

    if (points != nullptr) {
        for (size_t i = 0; i < count; ++i) {
            const auto &pt = points[i];
            if (!std::isfinite(pt.x) || !in_spatial_gate(pt.y, pt.z, cfg)) {
                continue;
            }
            if (std::fabs(pt.x - cfg.door_x_center_m) > 3.5F) {
                continue;
            }
            ++valid_pts;
            const int32_t cid = pt.cluster_id >= 0 ? pt.cluster_id : -1;
            int found = -1;
            for (size_t c = 0; c < cl_count; ++c) {
                if (clusters[c].cid == cid) {
                    found = static_cast<int>(c);
                    break;
                }
            }
            if (found < 0 && cl_count < 12) {
                found = static_cast<int>(cl_count++);
                clusters[found] = {cid, 0.0F, 0.0F, 0.0F, 0};
            }
            if (found >= 0) {
                clusters[found].sx += pt.x;
                clusters[found].sy += pt.y;
                clusters[found].sz += pt.z;
                ++clusters[found].cnt;
            }
        }
    }

    s_last_pc_points = valid_pts;
    if (valid_pts >= 3) {
        s_last_pc_active_ms = now_ms;
    }

    /* Update stitch pool expiry and keep stitch anchor fresh if a cluster follows it */
    for (size_t s = 0; s < kMaxStitchSlots; ++s) {
        if (!s_stitch[s].active) {
            continue;
        }
        if ((now_ms - s_stitch[s].expired_ms) > kStitchWindowMs) {
            s_stitch[s].active = false;
            continue;
        }
        for (size_t c = 0; c < cl_count; ++c) {
            if (clusters[c].cnt < 3) {
                continue;
            }
            const float cx = clusters[c].sx / clusters[c].cnt;
            const float cy = clusters[c].sy / clusters[c].cnt;
            if (std::hypot(cx - s_stitch[s].x, cy - s_stitch[s].y) <= 0.55F) {
                s_stitch[s].x = cx;
                s_stitch[s].y = cy;
                s_stitch[s].min_x = std::min(s_stitch[s].min_x, cx);
                s_stitch[s].max_x = std::max(s_stitch[s].max_x, cx);
                break;
            }
        }
    }

    /* Only run virtual point-cloud fallback when 0x0A04 has been absent >= 250ms */
    if ((now_ms - s_last_target_seen_ms) < 250) {
        return;
    }

    const float l = std::max(0.05F, cfg.hysteresis_half_m);
    bool virt_matched[kMaxVirtTracks] = {};

    for (size_t c = 0; c < cl_count; ++c) {
        if (clusters[c].cid < 0 || clusters[c].cnt < 4) {
            continue;
        }
        const float cx = clusters[c].sx / clusters[c].cnt;
        const float cy = clusters[c].sy / clusters[c].cnt;

        int best_v = -1;
        float best_d2 = kStitchMaxDistM * kStitchMaxDistM;
        for (size_t v = 0; v < kMaxVirtTracks; ++v) {
            if (!s_virt[v].active || virt_matched[v]) {
                continue;
            }
            const float d2 = (cx - s_virt[v].x) * (cx - s_virt[v].x) +
                             (cy - s_virt[v].y) * (cy - s_virt[v].y);
            if (d2 <= best_d2) {
                best_d2 = d2;
                best_v = static_cast<int>(v);
            }
        }

        if (best_v < 0) {
            for (size_t v = 0; v < kMaxVirtTracks; ++v) {
                if (!s_virt[v].active) {
                    best_v = static_cast<int>(v);
                    const cross_side_t side = classify_x(cx, cfg);
                    s_virt[v] = {
                        true,
                        (side == kSideNeg || side == kSidePos) ? side : kSideNone,
                        cx, cy, cx, cx, now_ms, 1
                    };
                    break;
                }
            }
            if (best_v >= 0) {
                virt_matched[best_v] = true;
            }
            continue;
        }

        virt_track_t &vt = s_virt[best_v];
        virt_matched[best_v] = true;
        vt.x = cx;
        vt.y = cy;
        vt.min_x = std::min(vt.min_x, cx);
        vt.max_x = std::max(vt.max_x, cx);
        vt.last_ms = now_ms;
        ++vt.seen_frames;

        const cross_side_t side = classify_x(cx, cfg);
        if (vt.origin_side == kSideNone) {
            if ((side == kSideNeg || side == kSidePos) && vt.seen_frames >= 2) {
                vt.origin_side = side;
            }
        } else if ((vt.origin_side == kSideNeg && side == kSidePos) ||
                   (vt.origin_side == kSidePos && side == kSideNeg)) {
            if ((vt.max_x - vt.min_x) >= 1.5F * l && vt.seen_frames >= 4 &&
                (now_ms - s_last_target_count_ms) >= 1000 &&
                (now_ms - s_last_virt_count_ms) >= 1200 &&
                fft_window_has_pulse(now_ms, cfg)) {
                const bool neg_to_pos = (vt.origin_side == kSideNeg);
                s_last_virt_count_ms = now_ms;
                record_crossing(neg_to_pos, now_ms, "0x0A08_pc",
                                clusters[c].cid, cx, cy, s_latest_fft_gain);
                vt.origin_side = side;
                vt.min_x = cx;
                vt.max_x = cx;
            }
        }
    }

    for (size_t v = 0; v < kMaxVirtTracks; ++v) {
        if (s_virt[v].active && !virt_matched[v] && (now_ms - s_virt[v].last_ms) > kTrackExpireMs) {
            s_virt[v].active = false;
        }
    }
}

void emotion_radar_counter_on_targets(const emotion_radar_raw_target_t *targets,
                                      size_t count, int64_t now_ms)
{
    if (!s_initialized) {
        return;
    }
    emotion_radar_counter_config_t cfg;
    portENTER_CRITICAL(&s_counter_lock);
    cfg = s_cfg;
    portEXIT_CRITICAL(&s_counter_lock);
    if (!cfg.enabled) {
        return;
    }

    if (count > 0) {
        s_last_target_seen_ms = now_ms;
    }

    const float l = std::max(0.05F, cfg.hysteresis_half_m);
    bool seen_slot[kMaxTrackSlots] = {};

    if (targets != nullptr) {
        for (size_t i = 0; i < count; ++i) {
            const auto &tg = targets[i];
            if (!std::isfinite(tg.x) || !std::isfinite(tg.y) || !std::isfinite(tg.z)) {
                continue;
            }
            const bool gated = in_spatial_gate(tg.y, tg.z, cfg);

            /* Cancel nearby virtual point-cloud tracks to prevent double counting */
            for (size_t v = 0; v < kMaxVirtTracks; ++v) {
                if (s_virt[v].active &&
                    std::hypot(tg.x - s_virt[v].x, tg.y - s_virt[v].y) <= 0.90F) {
                    s_virt[v].active = false;
                }
            }

            int idx = -1;
            for (size_t s = 0; s < kMaxTrackSlots; ++s) {
                if (s_tracks[s].active && s_tracks[s].track_id == tg.track_id) {
                    idx = static_cast<int>(s);
                    break;
                }
            }

            if (idx < 0) {
                for (size_t s = 0; s < kMaxTrackSlots; ++s) {
                    if (!s_tracks[s].active) {
                        idx = static_cast<int>(s);
                        break;
                    }
                }
                if (idx < 0) {
                    int64_t oldest = INT64_MAX;
                    for (size_t s = 0; s < kMaxTrackSlots; ++s) {
                        if (s_tracks[s].last_ms < oldest) {
                            oldest = s_tracks[s].last_ms;
                            idx = static_cast<int>(s);
                        }
                    }
                }
                if (idx < 0) {
                    continue;
                }

                track_slot_t &slot = s_tracks[idx];
                slot = {};
                slot.active = true;
                slot.track_id = tg.track_id;
                slot.x = tg.x;
                slot.y = tg.y;
                slot.z = tg.z;
                slot.min_x = tg.x;
                slot.max_x = tg.x;
                slot.first_ms = now_ms;
                slot.last_ms = now_ms;
                slot.seen_frames = 1;

                stitch_slot_t stitched = {};
                if (consume_stitch_match(tg.x, tg.y, now_ms, &stitched)) {
                    slot.origin_side = stitched.origin_side;
                    slot.min_x = std::min(stitched.min_x, tg.x);
                    slot.max_x = std::max(stitched.max_x, tg.x);
                    slot.first_ms = stitched.first_ms;
                    slot.seen_frames = stitched.seen_frames + 1;
                }
            } else {
                track_slot_t &slot = s_tracks[idx];
                slot.x = tg.x;
                slot.y = tg.y;
                slot.z = tg.z;
                slot.min_x = std::min(slot.min_x, tg.x);
                slot.max_x = std::max(slot.max_x, tg.x);
                slot.last_ms = now_ms;
                ++slot.seen_frames;
            }

            seen_slot[idx] = true;
            if (!gated) {
                continue;
            }

            track_slot_t &slot = s_tracks[idx];
            const cross_side_t side = classify_x(tg.x, cfg);
            if (slot.origin_side == kSideNone) {
                if ((side == kSideNeg || side == kSidePos) && slot.seen_frames >= 2) {
                    slot.origin_side = side;
                }
            } else if ((slot.origin_side == kSideNeg && side == kSidePos) ||
                       (slot.origin_side == kSidePos && side == kSideNeg)) {
                if ((slot.max_x - slot.min_x) >= 1.5F * l && slot.seen_frames >= 3 &&
                    (slot.counted_ms == 0 || (now_ms - slot.counted_ms) >= kCountCooldownMs) &&
                    fft_window_has_pulse(now_ms, cfg)) {
                    const bool neg_to_pos = (slot.origin_side == kSideNeg);
                    slot.counted_ms = now_ms;
                    s_last_target_count_ms = now_ms;
                    record_crossing(neg_to_pos, now_ms, "0x0A04",
                                    slot.track_id, tg.x, tg.y, s_latest_fft_gain);
                    slot.origin_side = side;
                    slot.min_x = tg.x;
                    slot.max_x = tg.x;
                }
            }
        }
    }

    for (size_t s = 0; s < kMaxTrackSlots; ++s) {
        if (!s_tracks[s].active || seen_slot[s]) {
            continue;
        }
        if ((now_ms - s_tracks[s].last_ms) >= kTrackExpireMs) {
            if (std::fabs(s_tracks[s].x - cfg.door_x_center_m) <= (l + 0.60F)) {
                add_to_stitch_pool(s_tracks[s], now_ms);
            }
            s_tracks[s].active = false;
        }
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
