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
#include "rs485_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 12 位十进制表号 ASCII -> 6 字节小端 BCD 地址 */
bool rs485_dlt645_parse_addr_str(const char *digits12, uint8_t out_addr[6]);

/* 构造 DL/T645-2007 读数据帧 (di 按 DI3..DI0 顺序传入，线上传输 DI0..DI3 并 +0x33) */
bool rs485_dlt645_build_read(const uint8_t addr[6], const uint8_t di[4],
                            bool with_preamble, uint8_t *out, size_t cap,
                            size_t *out_len);

/* 解码 DL/T645-2007 响应帧 (自动跳过前导 0xFE，校验帧头/地址/CS/0x16 并 -0x33) */
bool rs485_dlt645_decode(const uint8_t expected_addr[6],
                        const uint8_t *raw, size_t raw_len,
                        uint8_t *out_ctrl,
                        uint8_t *out_data, size_t data_cap,
                        size_t *out_data_len);

/* 通过 rs485_bus 原子执行一次 DL/T645-2007 数据标识读取 */
esp_err_t rs485_dlt645_read_di(const rs485_line_cfg_t *line,
                              const uint8_t addr[6], const uint8_t di[4],
                              uint8_t *out_data, size_t data_cap,
                              size_t *out_data_len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
