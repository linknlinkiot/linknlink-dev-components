#pragma once

#include <stddef.h>
#include <stdint.h>

#include "emotion_radar.h"

void emotion_radar_counter_init(void);
void emotion_radar_counter_on_fft(const float *fft_db, size_t bins, int64_t now_ms);
void emotion_radar_counter_on_point_cloud(const emotion_radar_cloud_point_t *points,
                                          size_t count, int64_t now_ms);
void emotion_radar_counter_on_targets(const emotion_radar_raw_target_t *targets,
                                      size_t count, int64_t now_ms);
