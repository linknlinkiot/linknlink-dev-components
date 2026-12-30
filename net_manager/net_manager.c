/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"

#include "board_io.h"
#if CONFIG_ETH_USE_SPI_ETHERNET
#include "eth_w5500.h"
#endif
#if CONFIG_LWIP_PPP_SUPPORT
#include "modem_4g.h"
#endif
#include "net_manager.h"

static const char *TAG = "net_manager";

static SemaphoreHandle_t s_lock = NULL;
static esp_netif_t *s_wifi_netif = NULL;
static bool s_eth_got_ip = false;
static bool s_wifi_got_ip = false;
static bool s_ppp_got_ip = false;
static net_iface_t s_active_iface = NET_IFACE_NONE;
static char s_eth_ip[16] = {0};
static char s_wifi_ip[16] = {0};
static char s_ppp_ip[16] = {0};
static bool s_initialized = false;

const char *net_manager_iface_name(net_iface_t iface)
{
    switch (iface) {
    case NET_IFACE_ETH:  return "ETH(br0)";
    case NET_IFACE_WIFI: return "Wi-Fi";
    case NET_IFACE_4G:   return "4G(PPP)";
    default:                  return "NONE";
    }
}

static esp_netif_t *netif_for_iface(net_iface_t iface)
{
    switch (iface) {
#if CONFIG_ETH_USE_SPI_ETHERNET
    case NET_IFACE_ETH:  return eth_w5500_get_main_netif();
#endif
    case NET_IFACE_WIFI: return s_wifi_netif;
#if CONFIG_LWIP_PPP_SUPPORT
    case NET_IFACE_4G:   return modem_4g_get_netif();
#endif
    default:                  return NULL;
    }
}

static void update_default_route_locked(void)
{
    /* 严格执行优先级：以太网 (br0) > Wi-Fi STA > 4G PPP */
    net_iface_t target = NET_IFACE_NONE;
    if (s_eth_got_ip) {
        target = NET_IFACE_ETH;
    } else if (s_wifi_got_ip) {
        target = NET_IFACE_WIFI;
    } else if (s_ppp_got_ip) {
        target = NET_IFACE_4G;
    }

    if (target != s_active_iface) {
        ESP_LOGI(TAG, "Default uplink switched: %s -> %s",
                 net_manager_iface_name(s_active_iface), net_manager_iface_name(target));
        s_active_iface = target;
    }

    esp_netif_t *netif = netif_for_iface(target);
    if (netif != NULL) {
        esp_netif_set_default_netif(netif);
    }
}

static void on_net_event(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    xSemaphoreTake(s_lock, portMAX_DELAY);

    if (event_base == IP_EVENT) {
#if CONFIG_ETH_USE_SPI_ETHERNET
        if (event_id == IP_EVENT_ETH_GOT_IP) {
            ip_event_got_ip_t *e = (ip_event_got_ip_t *)event_data;
            s_eth_got_ip = true;
            snprintf(s_eth_ip, sizeof(s_eth_ip), IPSTR, IP2STR(&e->ip_info.ip));
            update_default_route_locked();
        } else if (event_id == IP_EVENT_ETH_LOST_IP) {
            s_eth_got_ip = false;
            s_eth_ip[0] = '\0';
            update_default_route_locked();
        } else
#endif
        if (event_id == IP_EVENT_STA_GOT_IP) {
            ip_event_got_ip_t *e = (ip_event_got_ip_t *)event_data;
            s_wifi_got_ip = true;
            snprintf(s_wifi_ip, sizeof(s_wifi_ip), IPSTR, IP2STR(&e->ip_info.ip));
            board_io_set_led(BOARD_LED_WIFI, BOARD_LED_MODE_ON);
            update_default_route_locked();
        }
#if CONFIG_LWIP_PPP_SUPPORT
        else if (event_id == IP_EVENT_PPP_GOT_IP) {
            ip_event_got_ip_t *e = (ip_event_got_ip_t *)event_data;
            s_ppp_got_ip = true;
            snprintf(s_ppp_ip, sizeof(s_ppp_ip), IPSTR, IP2STR(&e->ip_info.ip));
            update_default_route_locked();
        } else if (event_id == IP_EVENT_PPP_LOST_IP) {
            s_ppp_got_ip = false;
            s_ppp_ip[0] = '\0';
            update_default_route_locked();
        }
#endif
    } else if (event_base == WIFI_EVENT) {
        if (event_id == WIFI_EVENT_STA_START) {
            wifi_config_t cfg = {0};
            if (esp_wifi_get_config(WIFI_IF_STA, &cfg) == ESP_OK && cfg.sta.ssid[0] != '\0') {
                ESP_LOGI(TAG, "Saved Wi-Fi SSID found (%s), connecting...", (char *)cfg.sta.ssid);
                board_io_set_led(BOARD_LED_WIFI, BOARD_LED_MODE_BLINK_SLOW);
                esp_wifi_connect();
            } else {
                ESP_LOGI(TAG, "No saved Wi-Fi SSID; waiting for provisioning (Phase 3)");
                board_io_set_led(BOARD_LED_WIFI, BOARD_LED_MODE_BLINK_FAST);
            }
        } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
            s_wifi_got_ip = false;
            s_wifi_ip[0] = '\0';
            wifi_config_t cfg = {0};
            if (esp_wifi_get_config(WIFI_IF_STA, &cfg) == ESP_OK && cfg.sta.ssid[0] != '\0') {
                board_io_set_led(BOARD_LED_WIFI, BOARD_LED_MODE_BLINK_SLOW);
                esp_wifi_connect();
            } else {
                board_io_set_led(BOARD_LED_WIFI, BOARD_LED_MODE_BLINK_FAST);
            }
            update_default_route_locked();
        }
    }

    xSemaphoreGive(s_lock);
}

static esp_err_t init_wifi_sta(void)
{
    s_wifi_netif = esp_netif_create_default_wifi_sta();
    if (!s_wifi_netif) {
        return ESP_FAIL;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    return ESP_OK;
}

esp_err_t net_manager_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        return ESP_ERR_NO_MEM;
    }

    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &on_net_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &on_net_event, NULL));

    esp_err_t ret = ESP_OK;
#if CONFIG_ETH_USE_SPI_ETHERNET
    /* 1. 启动双 W5500 以太网二层透明网桥 (br0) */
    eth_w5500_mgr_config_t eth_cfg = ETH_W5500_MGR_DEFAULT_CONFIG();
    eth_cfg.mode = ETH_W5500_MODE_BRIDGE;
    ret = eth_w5500_init(&eth_cfg);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Dual Ethernet init failed (%s), continuing with Wi-Fi / 4G", esp_err_to_name(ret));
    }
#endif

    /* 2. 启动 Wi-Fi STA */
    ret = init_wifi_sta();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Wi-Fi STA init failed (%s)", esp_err_to_name(ret));
    }

#if CONFIG_LWIP_PPP_SUPPORT
    /* 3. 启动 4G Cat.1 (ML307C) PPP 后台拨号 */
    ret = modem_4g_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "4G PPP init failed (%s)", esp_err_to_name(ret));
    }
#endif

    s_initialized = true;
    ESP_LOGI(TAG, "Network manager initialized (priority: ETH br0 > Wi-Fi > 4G PPP)");
    return ESP_OK;
}

net_iface_t net_manager_get_active_iface(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    net_iface_t iface = s_active_iface;
    xSemaphoreGive(s_lock);
    return iface;
}

esp_netif_t *net_manager_get_active_netif(void)
{
    return netif_for_iface(net_manager_get_active_iface());
}

bool net_manager_get_active_ip(char *buf, size_t len)
{
    if (!buf || len == 0) {
        return false;
    }
    buf[0] = '\0';
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const char *src = NULL;
    if (s_active_iface == NET_IFACE_ETH) src = s_eth_ip;
    else if (s_active_iface == NET_IFACE_WIFI) src = s_wifi_ip;
    else if (s_active_iface == NET_IFACE_4G) src = s_ppp_ip;
    if (src && src[0] != '\0') {
        snprintf(buf, len, "%s", src);
    }
    bool ok = (buf[0] != '\0');
    xSemaphoreGive(s_lock);
    return ok;
}

bool net_manager_is_online(void)
{
    return net_manager_get_active_iface() != NET_IFACE_NONE;
}

void net_manager_get_status(net_status_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    xSemaphoreTake(s_lock, portMAX_DELAY);
    out->active_iface = s_active_iface;
    out->eth_got_ip = s_eth_got_ip;
    out->wifi_got_ip = s_wifi_got_ip;
    out->ppp_got_ip = s_ppp_got_ip;
    const char *src = NULL;
    if (s_active_iface == NET_IFACE_ETH) src = s_eth_ip;
    else if (s_active_iface == NET_IFACE_WIFI) src = s_wifi_ip;
    else if (s_active_iface == NET_IFACE_4G) src = s_ppp_ip;
    if (src && src[0] != '\0') {
        snprintf(out->active_ip, sizeof(out->active_ip), "%s", src);
    }
    xSemaphoreGive(s_lock);
}
