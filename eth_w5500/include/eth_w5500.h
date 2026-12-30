/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_eth.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ETH_W5500_MODE_BRIDGE = 0,       /* IEEE 802.1D 二层透明桥接 (br0, 正常业务模式) */
    ETH_W5500_MODE_INDEPENDENT,      /* 双独立网口模式 (产测交叉网线 L2 回环模式) */
} eth_w5500_mode_t;

typedef struct {
    eth_w5500_mode_t mode;
    int port1_spi_clock_mhz;
    int port2_spi_clock_mhz;
    bool auto_start;
} eth_w5500_mgr_config_t;

#define ETH_W5500_MGR_DEFAULT_CONFIG() { \
    .mode = ETH_W5500_MODE_BRIDGE, \
    .port1_spi_clock_mhz = 14, \
    .port2_spi_clock_mhz = 14, \
    .auto_start = true, \
}

typedef struct {
    bool port1_link_up;
    bool port2_link_up;
    bool got_ip;
    esp_netif_ip_info_t ip_info;
} eth_w5500_status_t;

esp_err_t eth_w5500_init(const eth_w5500_mgr_config_t *config);
void eth_w5500_hardware_reset(void);
esp_eth_handle_t eth_w5500_get_eth1_handle(void);
esp_eth_handle_t eth_w5500_get_eth2_handle(void);
esp_netif_t *eth_w5500_get_main_netif(void);
esp_err_t eth_w5500_get_status(eth_w5500_status_t *status);

#ifdef __cplusplus
}
#endif
