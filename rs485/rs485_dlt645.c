/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include "rs485_dlt645.h"

static uint8_t calc_cs(const uint8_t *data, size_t len)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum = (uint8_t)(sum + data[i]);
    }
    return sum;
}

bool rs485_dlt645_parse_addr_str(const char *digits12, uint8_t out_addr[6])
{
    if (!digits12 || !out_addr || strlen(digits12) != 12) {
        return false;
    }
    for (size_t i = 0; i < 12; i++) {
        if (digits12[i] < '0' || digits12[i] > '9') {
            return false;
        }
    }
    for (size_t i = 0; i < 6; i++) {
        size_t hi = 10U - i * 2U;
        out_addr[i] = (uint8_t)(((digits12[hi] - '0') << 4U) | (digits12[hi + 1U] - '0'));
    }
    return true;
}

bool rs485_dlt645_build_read(const uint8_t addr[6], const uint8_t di[4],
                            bool with_preamble, uint8_t *out, size_t cap,
                            size_t *out_len)
{
    size_t offset = with_preamble ? 4U : 0U;
    if (!addr || !di || !out || !out_len || cap < offset + 16U) {
        return false;
    }
    if (with_preamble) {
        memset(out, 0xFE, 4);
    }
    uint8_t *f = out + offset;
    f[0] = 0x68;
    memcpy(f + 1, addr, 6);
    f[7] = 0x68;
    f[8] = 0x11; /* 读数据 */
    f[9] = 0x04;
    for (size_t i = 0; i < 4; i++) {
        f[10 + i] = (uint8_t)(di[3 - i] + 0x33);
    }
    f[14] = calc_cs(f, 14);
    f[15] = 0x16;
    *out_len = offset + 16U;
    return true;
}

bool rs485_dlt645_decode(const uint8_t expected_addr[6],
                        const uint8_t *raw, size_t raw_len,
                        uint8_t *out_ctrl,
                        uint8_t *out_data, size_t data_cap,
                        size_t *out_data_len)
{
    if (!raw || !out_ctrl || !out_data_len) {
        return false;
    }
    size_t pos = 0;
    while (pos < raw_len && raw[pos] == 0xFE) {
        pos++;
    }
    if (raw_len - pos < 12U) {
        return false;
    }
    const uint8_t *f = raw + pos;
    if (f[0] != 0x68 || f[7] != 0x68) {
        return false;
    }
    size_t dlen = f[9];
    size_t flen = 12U + dlen;
    if (raw_len - pos < flen || f[flen - 1] != 0x16) {
        return false;
    }
    if (calc_cs(f, flen - 2) != f[flen - 2]) {
        return false;
    }
    if (expected_addr && memcmp(f + 1, expected_addr, 6) != 0) {
        return false;
    }
    if (dlen > data_cap || (dlen > 0 && !out_data)) {
        return false;
    }
    for (size_t i = 0; i < dlen; i++) {
        out_data[i] = (uint8_t)(f[10 + i] - 0x33);
    }
    *out_ctrl = f[8];
    *out_data_len = dlen;
    return true;
}

esp_err_t rs485_dlt645_read_di(const rs485_line_cfg_t *line,
                              const uint8_t addr[6], const uint8_t di[4],
                              uint8_t *out_data, size_t data_cap,
                              size_t *out_data_len, uint32_t timeout_ms)
{
    if (!line || !addr || !di || !out_data_len) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t req[24];
    size_t req_len = 0;
    if (!rs485_dlt645_build_read(addr, di, true, req, sizeof(req), &req_len)) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t resp[128];
    int rx_len = rs485_bus_transceive(line, req, req_len, resp, sizeof(resp), timeout_ms);
    if (rx_len <= 0) {
        return ESP_ERR_TIMEOUT;
    }

    uint8_t ctrl = 0;
    if (!rs485_dlt645_decode(addr, resp, (size_t)rx_len, &ctrl, out_data, data_cap, out_data_len)) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (ctrl != 0x91 && ctrl != 0xB1) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}
