/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BOARD_LED_WIFI = 0,
    BOARD_LED_4G,
    BOARD_LED_JK,
    BOARD_LED_MAX,
} board_led_id_t;

typedef enum {
    BOARD_LED_MODE_OFF = 0,
    BOARD_LED_MODE_ON,
    BOARD_LED_MODE_BLINK_FAST,   /* 250ms 翻转 (配网/拨号) */
    BOARD_LED_MODE_BLINK_SLOW,   /* 1000ms 翻转 (连接中/告警) */
} board_led_mode_t;

/** 长按 > 5s 恢复出厂回调 */
typedef void (*board_factory_reset_cb_t)(void);

/**
 * @brief 初始化板载外设（3 颗 LED、继电器、ADC1、SW1 按键监控）
 */
esp_err_t board_io_init(void);

/**
 * @brief 设置指定指示灯工作模式
 */
void board_io_set_led(board_led_id_t id, board_led_mode_t mode);

/**
 * @brief 设置交流继电器状态（默认同步驱动 JK-LED）
 */
void board_io_set_relay(bool on);

/**
 * @brief 读取交流继电器当前状态
 */
bool board_io_get_relay(void);

/**
 * @brief 读取外部 ADC1 (IO9) 单次采样值（毫伏与原始值）
 */
esp_err_t board_io_adc_read_mv(int *out_mv, int *out_raw);

/**
 * @brief 注册 SW1 长按 5 秒恢复出厂回调
 */
void board_io_register_reset_cb(board_factory_reset_cb_t cb);

/**
 * @brief 上电检测 JP1 UART0 (IO43/44) 是否收到产测入口指令 "AT#ATECAL -S"
 *
 * - 若收到 "AT#ATECAL -S" 或 "AT#ATECAL\r"：保留 UART0 驱动在 IO43/44，返回 true；
 * - 若超时未收到：卸载 UART0 驱动释放外设，以便正常业务态重映射到 433 (IO42/41)，返回 false。
 */
bool board_io_check_factory_entry(uint32_t window_ms);

#ifdef __cplusplus
}
#endif
