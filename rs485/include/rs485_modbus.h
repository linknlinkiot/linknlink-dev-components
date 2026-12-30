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

uint16_t rs485_modbus_crc16(const uint8_t *data, size_t len);

/* FC03 (Holding) / FC04 (Input) 寄存器读取 */
esp_err_t rs485_modbus_read_regs(const rs485_line_cfg_t *line,
                                uint8_t slave_id, uint8_t fc,
                                uint16_t start_reg, uint16_t count,
                                uint16_t *out_regs, uint32_t timeout_ms);

/* FC01 (Coil) / FC02 (Discrete Input) 位读取 */
esp_err_t rs485_modbus_read_bits(const rs485_line_cfg_t *line,
                                uint8_t slave_id, uint8_t fc,
                                uint16_t start_addr, uint16_t count,
                                uint8_t *out_bytes, size_t out_cap,
                                uint32_t timeout_ms);

/* FC05 写单个线圈 */
esp_err_t rs485_modbus_write_single_coil(const rs485_line_cfg_t *line,
                                        uint8_t slave_id, uint16_t addr,
                                        bool value, uint32_t timeout_ms);

/* FC06 写单个保持寄存器 */
esp_err_t rs485_modbus_write_single_reg(const rs485_line_cfg_t *line,
                                       uint8_t slave_id, uint16_t reg,
                                       uint16_t value, uint32_t timeout_ms);

/* FC10 写多个保持寄存器 */
esp_err_t rs485_modbus_write_multi_regs(const rs485_line_cfg_t *line,
                                       uint8_t slave_id, uint16_t start_reg,
                                       const uint16_t *values, uint16_t count,
                                       uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
