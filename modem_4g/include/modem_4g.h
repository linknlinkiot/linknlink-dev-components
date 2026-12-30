/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t modem_4g_init(void);
void modem_4g_check(void);
bool modem_4g_is_connected(void);
const char *modem_4g_get_error_reason(void);
bool modem_4g_get_signal(int *rssi, int *ber);
void modem_4g_power_on(void);
void modem_4g_reset(void);
esp_netif_t *modem_4g_get_netif(void);

#ifdef __cplusplus
}
#endif
