/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "board_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 433MHz 模组通信协议命令字 (匹配 LL2380-I / emotion_433 协议) */
typedef enum {
    RF_433_CMD_NULL                     = 0x0000,
    RF_433_CMD_DEVICE_STATUS_INDICATION = 0x0B01,
    RF_433_CMD_DEVICE_SET_INDICATION    = 0x0B02,
    RF_433_CMD_DEVICE_STATUS_REP        = 0x0B03,
    RF_433_CMD_RESET_REQ                = 0x03E8,
    RF_433_CMD_RESET_CONFIRM            = 0x03E9,
    RF_433_CMD_NET_STATUS_REQ           = 0x03EB,
    RF_433_CMD_NET_STATUS_INDICATION    = 0x03EC,
    RF_433_CMD_TEST_MODULE_REQ          = 0x03F4,
    RF_433_CMD_TEST_MODULE_REP          = 0x03F5,
    RF_433_CMD_TEST_MODULE_INDICATION   = 0x03F6,
    RF_433_CMD_TX_DATA_REQ              = 0x03F8,
    RF_433_CMD_TX_DATA_REP              = 0x03F9,
    RF_433_CMD_RX_DATA_INDICATION       = 0x03F9,
    RF_433_CMD_READ_DID_REQ             = 0x0500,
    RF_433_CMD_READ_DID_CONFIRM         = 0x0501,
    RF_433_CMD_SET_DID_REQ              = 0x0502,
    RF_433_CMD_SET_DID_CONFIRM          = 0x0503,
    RF_433_CMD_READ_VER_REQ             = 0x0506,
    RF_433_CMD_READ_VER_CONFIRM         = 0x0507,
    RF_433_CMD_SET_CENTER_FREQ_REQ      = 0x0512,
    RF_433_CMD_SET_CENTER_FREQ_CONFIRM  = 0x0513,
    RF_433_CMD_SET_RX_CHANNEL_REQ       = 0x0514,
    RF_433_CMD_SET_RX_CHANNEL_CONFIRM   = 0x0515,
    RF_433_CMD_SET_FUNC_MODE_REQ        = 0x0520,
    RF_433_CMD_SET_FUNC_MODE_CONFIRM    = 0x0521,
    RF_433_CMD_TX_DATA_INDICATION       = 0x0525,
    RF_433_CMD_SET_BAUDRATE_REQ         = 0x0530,
    RF_433_CMD_SET_BAUDRATE_RESP        = 0x0531,
    RF_433_CMD_CLEAN_CONFIG_REQ         = 0x0534,
    RF_433_CMD_CLEAN_CONFIG_CONFIRM     = 0x0535,
} rf_433_cmd_t;

typedef void (*rf_433_rx_cb_t)(const uint8_t *data, uint16_t len, void *user_ctx);

typedef struct {
    uart_port_t uart_port;          /* 正常态默认 UART_NUM_0，产测态可传入 UART_NUM_1 */
    gpio_num_t pin_tx;              /* 默认 GPIO_NUM_42 */
    gpio_num_t pin_rx;              /* 默认 GPIO_NUM_41 */
    gpio_num_t pin_rst;             /* 默认 GPIO_NUM_NC (无独立复位脚，绝不触碰 IO1) */
    int baud_rate;                  /* 目标波特率，默认 115200 */
    bool auto_did_from_mac;
    uint8_t custom_did[6];
    uint8_t func_mode;
    uint8_t rx_channel;
    uint8_t center_freq;
    rf_433_rx_cb_t rx_callback;
    void *user_ctx;
} rf_433_config_t;

#if defined(BOARD_IO_433_PIN_TX) && defined(BOARD_IO_433_PIN_RX)
#define RF_433_DEFAULT_CONFIG() { \
    .uart_port = BOARD_IO_433_UART_NUM, \
    .pin_tx = BOARD_IO_433_PIN_TX, \
    .pin_rx = BOARD_IO_433_PIN_RX, \
    .pin_rst = BOARD_IO_433_PIN_RST, \
    .baud_rate = BOARD_IO_433_UART_BAUD, \
    .auto_did_from_mac = true, \
    .custom_did = {0xAA, 0xBB, 0x00, 0x00, 0x00, 0x00}, \
    .func_mode = 1, \
    .rx_channel = 1, \
    .center_freq = 1, \
    .rx_callback = NULL, \
    .user_ctx = NULL, \
}
#else
#define RF_433_DEFAULT_CONFIG() { \
    .uart_port = UART_NUM_0, \
    .pin_tx = GPIO_NUM_NC, \
    .pin_rx = GPIO_NUM_NC, \
    .pin_rst = GPIO_NUM_NC, \
    .baud_rate = 115200, \
    .auto_did_from_mac = true, \
    .custom_did = {0xAA, 0xBB, 0x00, 0x00, 0x00, 0x00}, \
    .func_mode = 1, \
    .rx_channel = 1, \
    .center_freq = 1, \
    .rx_callback = NULL, \
    .user_ctx = NULL, \
}
#endif

typedef struct {
    uint32_t tx_packets;
    uint32_t tx_bytes;
    uint32_t rx_packets;
    uint32_t rx_bytes;
    uint32_t rx_rf_packets;
    bool module_online;
    char version[32];
    uint8_t did[6];
} rf_433_stats_t;

esp_err_t rf_433_init(const rf_433_config_t *config);
esp_err_t rf_433_deinit(void);
bool rf_433_is_online(void);
esp_err_t rf_433_send_rf(const uint8_t *data, uint16_t len);
esp_err_t rf_433_register_rx_callback(rf_433_rx_cb_t cb, void *user_ctx);
esp_err_t rf_433_get_did(uint8_t did[6]);
esp_err_t rf_433_set_did(const uint8_t did[6]);
esp_err_t rf_433_self_test(void);
esp_err_t rf_433_get_stats(rf_433_stats_t *stats);

#ifdef __cplusplus
}
#endif
