/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 三网出口优先级枚举：ETH (br0) > Wi-Fi STA > 4G PPP */
typedef enum {
    NET_IFACE_NONE = 0,
    NET_IFACE_ETH,
    NET_IFACE_WIFI,
    NET_IFACE_4G,
} net_iface_t;

typedef struct {
    net_iface_t active_iface;
    bool eth_got_ip;
    bool wifi_got_ip;
    bool ppp_got_ip;
    char active_ip[16];
} net_status_t;

esp_err_t net_manager_init(void);
net_iface_t net_manager_get_active_iface(void);
const char *net_manager_iface_name(net_iface_t iface);
esp_netif_t *net_manager_get_active_netif(void);
bool net_manager_get_active_ip(char *buf, size_t len);
bool net_manager_is_online(void);
void net_manager_get_status(net_status_t *out);

#ifdef __cplusplus
}
#endif
