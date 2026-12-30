/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RS485_PORT_A = 0,  /* UA1: TX=IO5, RX=IO6, DE/RE=IO7 */
    RS485_PORT_B = 1,  /* UB1: TX=IO18, RX=IO8, DE/RE=IO17 */
    RS485_PORT_MAX = 2,
} rs485_port_t;

typedef enum {
    RS485_PARITY_NONE = 0,
    RS485_PARITY_EVEN,
    RS485_PARITY_ODD,
} rs485_parity_t;

typedef struct {
    rs485_port_t port;
    uint32_t baud_rate;
    uint8_t data_bits;      /* 7 或 8 */
    rs485_parity_t parity;
    uint8_t stop_bits;      /* 1 或 2 */
} rs485_line_cfg_t;

typedef struct {
    uint32_t tx_packets;
    uint32_t tx_bytes;
    uint32_t rx_packets;
    uint32_t rx_bytes;
    uint32_t errors;
} rs485_port_stats_t;

#define RS485_DEFAULT_MODBUS_CFG(p) { \
    .port = (p), \
    .baud_rate = 9600, \
    .data_bits = 8, \
    .parity = RS485_PARITY_NONE, \
    .stop_bits = 1, \
}

#define RS485_DEFAULT_DLT645_CFG(p) { \
    .port = (p), \
    .baud_rate = 2400, \
    .data_bits = 8, \
    .parity = RS485_PARITY_EVEN, \
    .stop_bits = 1, \
}

esp_err_t rs485_bus_init(void);
esp_err_t rs485_bus_deinit(void);

bool rs485_bus_begin(const rs485_line_cfg_t *cfg, uint32_t lock_timeout_ms);
void rs485_bus_end(void);

/**
 * @brief 原子化发送并接收一帧 RS-485 响应（自动加锁、切换端口/串口参数与隔离未激活总线）
 *
 * @return 实际接收字节数（0 表示超时无响应，<0 表示参数/总线错误）
 */
int rs485_bus_transceive(const rs485_line_cfg_t *cfg,
                              const uint8_t *tx, size_t tx_len,
                              uint8_t *rx, size_t rx_cap,
                              uint32_t timeout_ms);

esp_err_t rs485_bus_get_stats(rs485_port_t port, rs485_port_stats_t *out);

#ifdef __cplusplus
}
#endif
