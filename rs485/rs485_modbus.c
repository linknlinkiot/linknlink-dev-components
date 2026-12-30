/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include "esp_log.h"
#include "rs485_modbus.h"

static const char *TAG = "rs485_modbus";

uint16_t rs485_modbus_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static bool verify_crc(const uint8_t *frame, size_t len)
{
    if (!frame || len < 4) {
        return false;
    }
    uint16_t calc = rs485_modbus_crc16(frame, len - 2);
    uint16_t got = (uint16_t)(frame[len - 2] | (frame[len - 1] << 8));
    return calc == got;
}

esp_err_t rs485_modbus_read_regs(const rs485_line_cfg_t *line,
                                uint8_t slave_id, uint8_t fc,
                                uint16_t start_reg, uint16_t count,
                                uint16_t *out_regs, uint32_t timeout_ms)
{
    if (!line || !out_regs || (fc != 0x03 && fc != 0x04) || count == 0 || count > 125) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t req[8];
    req[0] = slave_id;
    req[1] = fc;
    req[2] = (uint8_t)(start_reg >> 8);
    req[3] = (uint8_t)(start_reg & 0xFF);
    req[4] = (uint8_t)(count >> 8);
    req[5] = (uint8_t)(count & 0xFF);
    uint16_t crc = rs485_modbus_crc16(req, 6);
    req[6] = (uint8_t)(crc & 0xFF);
    req[7] = (uint8_t)(crc >> 8);

    uint8_t resp[256];
    int rx_len = rs485_bus_transceive(line, req, sizeof(req), resp, sizeof(resp), timeout_ms);
    if (rx_len <= 0) {
        return ESP_ERR_TIMEOUT;
    }
    if ((size_t)rx_len == 5 && resp[0] == slave_id && resp[1] == (uint8_t)(fc | 0x80) && verify_crc(resp, 5)) {
        ESP_LOGW(TAG, "Modbus exception slave=%u fc=0x%02X code=0x%02X", slave_id, fc, resp[2]);
        return ESP_ERR_INVALID_RESPONSE;
    }
    size_t expected = 3U + (size_t)count * 2U + 2U;
    if ((size_t)rx_len < expected || !verify_crc(resp, expected) ||
        resp[0] != slave_id || resp[1] != fc || resp[2] != count * 2U) {
        return ESP_ERR_INVALID_CRC;
    }
    for (uint16_t i = 0; i < count; i++) {
        out_regs[i] = (uint16_t)((resp[3 + i * 2] << 8) | resp[4 + i * 2]);
    }
    return ESP_OK;
}

esp_err_t rs485_modbus_read_bits(const rs485_line_cfg_t *line,
                                uint8_t slave_id, uint8_t fc,
                                uint16_t start_addr, uint16_t count,
                                uint8_t *out_bytes, size_t out_cap,
                                uint32_t timeout_ms)
{
    size_t byte_cnt = (count + 7U) / 8U;
    if (!line || !out_bytes || (fc != 0x01 && fc != 0x02) || count == 0 || byte_cnt > out_cap || byte_cnt > 250) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t req[8];
    req[0] = slave_id;
    req[1] = fc;
    req[2] = (uint8_t)(start_addr >> 8);
    req[3] = (uint8_t)(start_addr & 0xFF);
    req[4] = (uint8_t)(count >> 8);
    req[5] = (uint8_t)(count & 0xFF);
    uint16_t crc = rs485_modbus_crc16(req, 6);
    req[6] = (uint8_t)(crc & 0xFF);
    req[7] = (uint8_t)(crc >> 8);

    uint8_t resp[256];
    int rx_len = rs485_bus_transceive(line, req, sizeof(req), resp, sizeof(resp), timeout_ms);
    if (rx_len <= 0) {
        return ESP_ERR_TIMEOUT;
    }
    if ((size_t)rx_len == 5 && resp[0] == slave_id && resp[1] == (uint8_t)(fc | 0x80) && verify_crc(resp, 5)) {
        ESP_LOGW(TAG, "Modbus exception slave=%u fc=0x%02X code=0x%02X", slave_id, fc, resp[2]);
        return ESP_ERR_INVALID_RESPONSE;
    }
    size_t expected = 3U + byte_cnt + 2U;
    if ((size_t)rx_len < expected || !verify_crc(resp, expected) ||
        resp[0] != slave_id || resp[1] != fc || resp[2] != byte_cnt) {
        return ESP_ERR_INVALID_CRC;
    }
    memcpy(out_bytes, resp + 3, byte_cnt);
    return ESP_OK;
}

static esp_err_t write_single_common(const rs485_line_cfg_t *line,
                                     uint8_t slave_id, uint8_t fc,
                                     uint16_t addr, uint16_t raw_val,
                                     uint32_t timeout_ms)
{
    uint8_t req[8];
    req[0] = slave_id;
    req[1] = fc;
    req[2] = (uint8_t)(addr >> 8);
    req[3] = (uint8_t)(addr & 0xFF);
    req[4] = (uint8_t)(raw_val >> 8);
    req[5] = (uint8_t)(raw_val & 0xFF);
    uint16_t crc = rs485_modbus_crc16(req, 6);
    req[6] = (uint8_t)(crc & 0xFF);
    req[7] = (uint8_t)(crc >> 8);

    uint8_t resp[16];
    int rx_len = rs485_bus_transceive(line, req, sizeof(req), resp, sizeof(resp), timeout_ms);
    if (rx_len <= 0) {
        return ESP_ERR_TIMEOUT;
    }
    if ((size_t)rx_len == 5 && resp[0] == slave_id && resp[1] == (uint8_t)(fc | 0x80) && verify_crc(resp, 5)) {
        ESP_LOGW(TAG, "Modbus write exception slave=%u fc=0x%02X code=0x%02X", slave_id, fc, resp[2]);
        return ESP_ERR_INVALID_RESPONSE;
    }
    if ((size_t)rx_len < 8 || memcmp(req, resp, 8) != 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

esp_err_t rs485_modbus_write_single_coil(const rs485_line_cfg_t *line,
                                        uint8_t slave_id, uint16_t addr,
                                        bool value, uint32_t timeout_ms)
{
    if (!line) {
        return ESP_ERR_INVALID_ARG;
    }
    return write_single_common(line, slave_id, 0x05, addr, value ? 0xFF00 : 0x0000, timeout_ms);
}

esp_err_t rs485_modbus_write_single_reg(const rs485_line_cfg_t *line,
                                       uint8_t slave_id, uint16_t reg,
                                       uint16_t value, uint32_t timeout_ms)
{
    if (!line) {
        return ESP_ERR_INVALID_ARG;
    }
    return write_single_common(line, slave_id, 0x06, reg, value, timeout_ms);
}

esp_err_t rs485_modbus_write_multi_regs(const rs485_line_cfg_t *line,
                                       uint8_t slave_id, uint16_t start_reg,
                                       const uint16_t *values, uint16_t count,
                                       uint32_t timeout_ms)
{
    if (!line || !values || count == 0 || count > 120) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t req[256];
    req[0] = slave_id;
    req[1] = 0x10;
    req[2] = (uint8_t)(start_reg >> 8);
    req[3] = (uint8_t)(start_reg & 0xFF);
    req[4] = (uint8_t)(count >> 8);
    req[5] = (uint8_t)(count & 0xFF);
    req[6] = (uint8_t)(count * 2U);
    for (uint16_t i = 0; i < count; i++) {
        req[7 + i * 2] = (uint8_t)(values[i] >> 8);
        req[8 + i * 2] = (uint8_t)(values[i] & 0xFF);
    }
    size_t body_len = 7U + (size_t)count * 2U;
    uint16_t crc = rs485_modbus_crc16(req, body_len);
    req[body_len] = (uint8_t)(crc & 0xFF);
    req[body_len + 1] = (uint8_t)(crc >> 8);

    uint8_t resp[16];
    int rx_len = rs485_bus_transceive(line, req, body_len + 2U, resp, sizeof(resp), timeout_ms);
    if (rx_len <= 0) {
        return ESP_ERR_TIMEOUT;
    }
    if ((size_t)rx_len == 5 && resp[0] == slave_id && resp[1] == 0x90 && verify_crc(resp, 5)) {
        ESP_LOGW(TAG, "Modbus FC10 exception slave=%u code=0x%02X", slave_id, resp[2]);
        return ESP_ERR_INVALID_RESPONSE;
    }
    if ((size_t)rx_len < 8 || !verify_crc(resp, 8) || memcmp(req, resp, 6) != 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}
