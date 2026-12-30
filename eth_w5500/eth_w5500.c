/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_eth.h"
#include "esp_eth_mac_w5500.h"
#include "esp_eth_phy_w5500.h"
#include "esp_netif.h"
#include "esp_netif_br_glue.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"

#include "board_pins.h"
#include "eth_w5500.h"

static const char *TAG = "eth_w5500";

typedef struct {
    esp_eth_handle_t eth_handle1;
    esp_eth_handle_t eth_handle2;
    esp_netif_t *eth_netif1;
    esp_netif_t *eth_netif2;
    esp_netif_t *br_netif;
    esp_netif_br_glue_handle_t br_glue;
    eth_w5500_mgr_config_t config;
    eth_w5500_status_t status;
    bool initialized;
} eth_w5500_ctx_t;

static eth_w5500_ctx_t s_eth_ctx = {0};

void eth_w5500_hardware_reset(void)
{
    ESP_LOGI(TAG, "Asserting hardware reset on GPIO%d for dual W5500 (UW1 & UW2)...", BOARD_IO_ETH_SHARED_PIN_RST);

    gpio_config_t cs_cfg = {
        .pin_bit_mask = (1ULL << BOARD_IO_ETH1_PIN_CS) | (1ULL << BOARD_IO_ETH2_PIN_CS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cs_cfg);
    gpio_set_level(BOARD_IO_ETH1_PIN_CS, 1);
    gpio_set_level(BOARD_IO_ETH2_PIN_CS, 1);

    gpio_config_t rst_cfg = {
        .pin_bit_mask = (1ULL << BOARD_IO_ETH_SHARED_PIN_RST),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&rst_cfg);

    gpio_set_level(BOARD_IO_ETH_SHARED_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(BOARD_IO_ETH_SHARED_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "Hardware reset released, RST level=%d", gpio_get_level(BOARD_IO_ETH_SHARED_PIN_RST));
}

static esp_err_t probe_w5500_chip(spi_host_device_t host, int cs_pin, int clk_mhz, const char *port_name)
{
    spi_device_handle_t spi_dev = NULL;
    spi_device_interface_config_t devcfg = {
        .command_bits = 16,
        .address_bits = 8,
        .mode = 0,
        .clock_speed_hz = clk_mhz * 1000 * 1000,
        .spics_io_num = cs_pin,
        .queue_size = 1,
    };
    esp_err_t ret = spi_bus_add_device(host, &devcfg, &spi_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "[%s] SPI probe add device failed: %s", port_name, esp_err_to_name(ret));
        return ret;
    }

    spi_transaction_t trans = {
        .cmd = 0x0039, /* VERSIONR */
        .addr = 0x00,
        .length = 8,
        .rxlength = 8,
        .flags = SPI_TRANS_USE_RXDATA,
    };
    ret = spi_device_polling_transmit(spi_dev, &trans);
    uint8_t ver = (ret == ESP_OK) ? trans.rx_data[0] : 0xEE;

    trans.cmd = 0x0000; /* MR */
    trans.addr = 0x00;
    ret = spi_device_polling_transmit(spi_dev, &trans);
    uint8_t mr = (ret == ESP_OK) ? trans.rx_data[0] : 0xEE;

    spi_bus_remove_device(spi_dev);

    ESP_LOGI(TAG, "[%s] SPI probe (CS=%d @ %dMHz): VERSIONR=0x%02X (expect 0x04), MR=0x%02X",
             port_name, cs_pin, clk_mhz, ver, mr);
    return (ver == 0x04) ? ESP_OK : ESP_FAIL;
}

static void on_eth_event(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;
    esp_eth_handle_t eth_handle = *(esp_eth_handle_t *)event_data;
    const char *port_name = (eth_handle == s_eth_ctx.eth_handle1) ? "Port1(UW1)" : "Port2(UW2)";

    switch (event_id) {
    case ETHERNET_EVENT_CONNECTED: {
        uint8_t mac[6] = {0};
        esp_eth_ioctl(eth_handle, ETH_CMD_G_MAC_ADDR, mac);
        ESP_LOGI(TAG, "[%s] Link UP, MAC=%02x:%02x:%02x:%02x:%02x:%02x",
                 port_name, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        if (eth_handle == s_eth_ctx.eth_handle1) {
            s_eth_ctx.status.port1_link_up = true;
        } else {
            s_eth_ctx.status.port2_link_up = true;
        }
        break;
    }
    case ETHERNET_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "[%s] Link DOWN", port_name);
        if (eth_handle == s_eth_ctx.eth_handle1) {
            s_eth_ctx.status.port1_link_up = false;
        } else {
            s_eth_ctx.status.port2_link_up = false;
        }
        break;
    case ETHERNET_EVENT_START:
        ESP_LOGI(TAG, "[%s] Started", port_name);
        break;
    case ETHERNET_EVENT_STOP:
        ESP_LOGI(TAG, "[%s] Stopped", port_name);
        break;
    default:
        break;
    }
}

static void on_ip_event(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;
    if (event_id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        s_eth_ctx.status.got_ip = true;
        memcpy(&s_eth_ctx.status.ip_info, &event->ip_info, sizeof(esp_netif_ip_info_t));
        ESP_LOGI(TAG, "Ethernet GOT IP: " IPSTR " / " IPSTR " gw " IPSTR,
                 IP2STR(&event->ip_info.ip), IP2STR(&event->ip_info.netmask), IP2STR(&event->ip_info.gw));
    } else if (event_id == IP_EVENT_ETH_LOST_IP) {
        s_eth_ctx.status.got_ip = false;
        ESP_LOGW(TAG, "Ethernet LOST IP");
    }
}

static esp_err_t init_spi_ports(void)
{
    spi_bus_config_t buscfg1 = {
        .miso_io_num = BOARD_IO_ETH1_PIN_MISO,
        .mosi_io_num = BOARD_IO_ETH1_PIN_MOSI,
        .sclk_io_num = BOARD_IO_ETH1_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    esp_err_t ret = spi_bus_initialize(BOARD_IO_ETH1_SPI_HOST, &buscfg1, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "SPI2 init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    spi_bus_config_t buscfg2 = {
        .miso_io_num = BOARD_IO_ETH2_PIN_MISO,
        .mosi_io_num = BOARD_IO_ETH2_PIN_MOSI,
        .sclk_io_num = BOARD_IO_ETH2_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    ret = spi_bus_initialize(BOARD_IO_ETH2_SPI_HOST, &buscfg2, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "SPI3 init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    return ESP_OK;
}

static esp_err_t create_w5500_driver(spi_host_device_t host, int cs_pin, int int_pin, int clk_mhz, esp_eth_handle_t *out_handle)
{
    spi_device_interface_config_t spi_devcfg = {
        .command_bits = 16,
        .address_bits = 8,
        .mode = 0,
        .clock_speed_hz = clk_mhz * 1000 * 1000,
        .spics_io_num = cs_pin,
        .queue_size = 20,
    };

    eth_w5500_config_t w5500_config = ETH_W5500_DEFAULT_CONFIG(host, &spi_devcfg);
    w5500_config.base.int_gpio_num = int_pin;

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = -1;
    phy_config.reset_gpio_num = -1;

    esp_eth_mac_t *mac = esp_eth_mac_new_w5500(&w5500_config, &mac_config);
    if (!mac) {
        return ESP_FAIL;
    }
    esp_eth_phy_t *phy = esp_eth_phy_new_w5500(&phy_config);
    if (!phy) {
        mac->del(mac);
        return ESP_FAIL;
    }

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    esp_err_t ret = esp_eth_driver_install(&eth_config, out_handle);
    if (ret != ESP_OK) {
        mac->del(mac);
        phy->del(phy);
        return ret;
    }
    return ESP_OK;
}

esp_err_t eth_w5500_init(const eth_w5500_mgr_config_t *config)
{
    if (s_eth_ctx.initialized) {
        return ESP_OK;
    }

    if (config) {
        s_eth_ctx.config = *config;
    } else {
        eth_w5500_mgr_config_t def = ETH_W5500_MGR_DEFAULT_CONFIG();
        s_eth_ctx.config = def;
    }

    ESP_LOGI(TAG, "Initializing Dual W5500 Ethernet (Mode: %s)",
             s_eth_ctx.config.mode == ETH_W5500_MODE_BRIDGE ? "L2 Bridge (br0)" : "Independent");

    eth_w5500_hardware_reset();
    ESP_ERROR_CHECK(init_spi_ports());

    esp_err_t isr_ret = gpio_install_isr_service(0);
    if (isr_ret != ESP_OK && isr_ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(isr_ret));
        return isr_ret;
    }

    (void)probe_w5500_chip(BOARD_IO_ETH1_SPI_HOST, BOARD_IO_ETH1_PIN_CS, s_eth_ctx.config.port1_spi_clock_mhz, "Port1(UW1)");
    (void)probe_w5500_chip(BOARD_IO_ETH2_SPI_HOST, BOARD_IO_ETH2_PIN_CS, s_eth_ctx.config.port2_spi_clock_mhz, "Port2(UW2)");

    esp_err_t r1 = create_w5500_driver(BOARD_IO_ETH1_SPI_HOST, BOARD_IO_ETH1_PIN_CS, BOARD_IO_ETH1_PIN_INT,
                                       s_eth_ctx.config.port1_spi_clock_mhz, &s_eth_ctx.eth_handle1);
    esp_err_t r2 = create_w5500_driver(BOARD_IO_ETH2_SPI_HOST, BOARD_IO_ETH2_PIN_CS, BOARD_IO_ETH2_PIN_INT,
                                       s_eth_ctx.config.port2_spi_clock_mhz, &s_eth_ctx.eth_handle2);
    if (r1 != ESP_OK && r2 != ESP_OK) {
        ESP_LOGE(TAG, "Both W5500 ports failed to initialize");
        return ESP_FAIL;
    }

    uint8_t base_mac[6] = {0};
    ESP_ERROR_CHECK(esp_read_mac(base_mac, ESP_MAC_ETH));
    uint8_t port2_mac[6];
    memcpy(port2_mac, base_mac, 6);
    port2_mac[0] |= 0x02; /* LAA */
    port2_mac[5] += 1;

    if (s_eth_ctx.eth_handle1) {
        ESP_ERROR_CHECK(esp_eth_ioctl(s_eth_ctx.eth_handle1, ETH_CMD_S_MAC_ADDR, base_mac));
    }
    if (s_eth_ctx.eth_handle2) {
        ESP_ERROR_CHECK(esp_eth_ioctl(s_eth_ctx.eth_handle2, ETH_CMD_S_MAC_ADDR, port2_mac));
    }

    ESP_ERROR_CHECK(esp_netif_init());

    if (s_eth_ctx.config.mode == ETH_W5500_MODE_BRIDGE && s_eth_ctx.eth_handle1 && s_eth_ctx.eth_handle2) {
        esp_netif_inherent_config_t eth1_cfg = ESP_NETIF_INHERENT_DEFAULT_ETH();
        eth1_cfg.if_key = "ETH_0";
        eth1_cfg.if_desc = "eth0_wan";
        eth1_cfg.route_prio = 50;
        eth1_cfg.flags = 0;
        esp_netif_config_t cfg1 = { .base = &eth1_cfg, .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH };
        s_eth_ctx.eth_netif1 = esp_netif_new(&cfg1);
        ESP_ERROR_CHECK(esp_netif_attach(s_eth_ctx.eth_netif1, esp_eth_new_netif_glue(s_eth_ctx.eth_handle1)));

        esp_netif_inherent_config_t eth2_cfg = ESP_NETIF_INHERENT_DEFAULT_ETH();
        eth2_cfg.if_key = "ETH_1";
        eth2_cfg.if_desc = "eth1_lan";
        eth2_cfg.route_prio = 40;
        eth2_cfg.flags = 0;
        esp_netif_config_t cfg2 = { .base = &eth2_cfg, .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH };
        s_eth_ctx.eth_netif2 = esp_netif_new(&cfg2);
        ESP_ERROR_CHECK(esp_netif_attach(s_eth_ctx.eth_netif2, esp_eth_new_netif_glue(s_eth_ctx.eth_handle2)));

        esp_netif_inherent_config_t br_cfg = ESP_NETIF_INHERENT_DEFAULT_BR();
        bridgeif_config_t bridge_info = {
            .max_fdb_dyn_entries = 16,
            .max_fdb_sta_entries = 4,
            .max_ports = 2,
        };
        br_cfg.bridge_info = &bridge_info;
        br_cfg.route_prio = 200; /* 最高优先级: br0 > Wi-Fi > 4G PPP */
        memcpy(br_cfg.mac, base_mac, 6);

        esp_netif_config_t netif_br_cfg = { .base = &br_cfg, .stack = ESP_NETIF_NETSTACK_DEFAULT_BR };
        s_eth_ctx.br_netif = esp_netif_new(&netif_br_cfg);

        s_eth_ctx.br_glue = esp_netif_br_glue_new();
        ESP_ERROR_CHECK(esp_netif_br_glue_add_port(s_eth_ctx.br_glue, s_eth_ctx.eth_netif1));
        ESP_ERROR_CHECK(esp_netif_br_glue_add_port(s_eth_ctx.br_glue, s_eth_ctx.eth_netif2));
        ESP_ERROR_CHECK(esp_netif_attach(s_eth_ctx.br_netif, s_eth_ctx.br_glue));

        bool promiscuous = true;
        esp_eth_ioctl(s_eth_ctx.eth_handle1, ETH_CMD_S_PROMISCUOUS, &promiscuous);
        esp_eth_ioctl(s_eth_ctx.eth_handle2, ETH_CMD_S_PROMISCUOUS, &promiscuous);
        ESP_LOGI(TAG, "L2 Bridge br0 created (route_prio=200)");
    } else {
        if (s_eth_ctx.eth_handle1) {
            esp_netif_config_t cfg1 = ESP_NETIF_DEFAULT_ETH();
            s_eth_ctx.eth_netif1 = esp_netif_new(&cfg1);
            ESP_ERROR_CHECK(esp_netif_attach(s_eth_ctx.eth_netif1, esp_eth_new_netif_glue(s_eth_ctx.eth_handle1)));
        }
        if (s_eth_ctx.eth_handle2) {
            esp_netif_config_t cfg2 = ESP_NETIF_DEFAULT_ETH();
            s_eth_ctx.eth_netif2 = esp_netif_new(&cfg2);
            ESP_ERROR_CHECK(esp_netif_attach(s_eth_ctx.eth_netif2, esp_eth_new_netif_glue(s_eth_ctx.eth_handle2)));
        }
    }

    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &on_eth_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &on_ip_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_LOST_IP, &on_ip_event, NULL);

    if (s_eth_ctx.config.auto_start) {
        if (s_eth_ctx.eth_handle1) ESP_ERROR_CHECK(esp_eth_start(s_eth_ctx.eth_handle1));
        if (s_eth_ctx.eth_handle2) ESP_ERROR_CHECK(esp_eth_start(s_eth_ctx.eth_handle2));
    }

    s_eth_ctx.initialized = true;
    return ESP_OK;
}

esp_eth_handle_t eth_w5500_get_eth1_handle(void) { return s_eth_ctx.eth_handle1; }
esp_eth_handle_t eth_w5500_get_eth2_handle(void) { return s_eth_ctx.eth_handle2; }

esp_netif_t *eth_w5500_get_main_netif(void)
{
    return (s_eth_ctx.config.mode == ETH_W5500_MODE_BRIDGE) ? s_eth_ctx.br_netif : s_eth_ctx.eth_netif1;
}

esp_err_t eth_w5500_get_status(eth_w5500_status_t *status)
{
    if (!status) {
        return ESP_ERR_INVALID_ARG;
    }
    *status = s_eth_ctx.status;
    return ESP_OK;
}
