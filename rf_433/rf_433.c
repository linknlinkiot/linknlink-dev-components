/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_mac.h"

#include "rf_433.h"

static const char *TAG = "rf_433";

#define RF433_BUF_SIZE          1024
#define RF433_FRAME_HEADER_SIZE 12
#define RF433_MAX_FRAME_SIZE    128

static rf_433_config_t s_cfg;
static rf_433_stats_t s_stats;
static SemaphoreHandle_t s_tx_mutex = NULL;
static TaskHandle_t s_rx_task = NULL;
static volatile bool s_running = false;
static bool s_initialized = false;

static uint16_t calculate_checksum(const uint8_t *data, uint16_t size)
{
    uint16_t sum = 0xbeaf;
    for (uint16_t i = 0; i < size; i++) {
        if (i == 4 || i == 5) {
            continue;
        }
        sum += data[i];
    }
    return sum;
}

static esp_err_t send_frame(uint16_t cmd_type, const uint8_t *payload, uint16_t size)
{
    if (!s_initialized || !s_tx_mutex) {
        return ESP_ERR_INVALID_STATE;
    }
    if (size + RF433_FRAME_HEADER_SIZE > RF433_MAX_FRAME_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t frame[RF433_MAX_FRAME_SIZE] = {0};
    frame[0] = 0xA5;
    frame[1] = 0xA5;
    frame[2] = 0x5A;
    frame[3] = 0x5A;
    frame[6] = cmd_type & 0xFF;
    frame[7] = (cmd_type >> 8) & 0xFF;
    frame[8] = size & 0xFF;
    frame[9] = (size >> 8) & 0xFF;
    frame[10] = 0;
    frame[11] = 0;

    if (payload && size > 0) {
        memcpy(&frame[RF433_FRAME_HEADER_SIZE], payload, size);
    }

    uint16_t total_len = RF433_FRAME_HEADER_SIZE + size;
    uint16_t cs = calculate_checksum(frame, total_len);
    frame[4] = cs & 0xFF;
    frame[5] = (cs >> 8) & 0xFF;

    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    int sent = uart_write_bytes(s_cfg.uart_port, (const char *)frame, total_len);
    uart_wait_tx_done(s_cfg.uart_port, pdMS_TO_TICKS(100));
    xSemaphoreGive(s_tx_mutex);

    if (sent == total_len) {
        s_stats.tx_packets++;
        s_stats.tx_bytes += total_len;
        return ESP_OK;
    }
    return ESP_FAIL;
}

static rf_433_cmd_t read_frame(uint8_t *out_payload, uint16_t *out_size,
                                 uint16_t max_size, uint32_t timeout_ms)
{
    static const uint8_t magic[4] = {0xA5, 0xA5, 0x5A, 0x5A};
    uint8_t temp = 0;
    uint8_t matched = 0;
    TickType_t start = xTaskGetTickCount();
    TickType_t limit = pdMS_TO_TICKS(timeout_ms);

    while ((xTaskGetTickCount() - start) < limit) {
        int r = uart_read_bytes(s_cfg.uart_port, &temp, 1, pdMS_TO_TICKS(30));
        if (r <= 0) {
            continue;
        }
        if (temp == magic[matched]) {
            matched++;
            if (matched == 4) {
                uint8_t hdr[8] = {0};
                if (uart_read_bytes(s_cfg.uart_port, hdr, sizeof(hdr), pdMS_TO_TICKS(200)) != sizeof(hdr)) {
                    matched = 0;
                    continue;
                }
                uint16_t cs_in = (uint16_t)(hdr[0] | (hdr[1] << 8));
                uint16_t cmd = (uint16_t)(hdr[2] | (hdr[3] << 8));
                uint16_t data_len = (uint16_t)(hdr[4] | (hdr[5] << 8));
                uint16_t ver = (uint16_t)(hdr[6] | (hdr[7] << 8));

                if (ver != 0 || data_len > max_size ||
                    data_len + RF433_FRAME_HEADER_SIZE > RF433_MAX_FRAME_SIZE) {
                    matched = 0;
                    continue;
                }

                uint8_t frame[RF433_MAX_FRAME_SIZE] = {0};
                memcpy(frame, magic, 4);
                memcpy(frame + 4, hdr, 8);

                if (data_len > 0) {
                    if (uart_read_bytes(s_cfg.uart_port, frame + 12, data_len, pdMS_TO_TICKS(300)) != data_len) {
                        matched = 0;
                        continue;
                    }
                }

                uint16_t cs_calc = calculate_checksum(frame, RF433_FRAME_HEADER_SIZE + data_len);
                if (cs_calc != cs_in) {
                    ESP_LOGW(TAG, "Frame checksum mismatch: in=0x%04X calc=0x%04X", cs_in, cs_calc);
                    matched = 0;
                    continue;
                }

                if (data_len > 0 && out_payload) {
                    memcpy(out_payload, frame + 12, data_len);
                }
                if (out_size) {
                    *out_size = data_len;
                }
                s_stats.rx_packets++;
                s_stats.rx_bytes += (uint32_t)(RF433_FRAME_HEADER_SIZE + data_len);
                return (rf_433_cmd_t)cmd;
            }
        } else {
            matched = (temp == magic[0]) ? 1 : 0;
        }
    }
    return RF_433_CMD_NULL;
}

static bool probe_version(char *ver_out, size_t ver_cap)
{
    uint8_t resp[64] = {0};
    uint16_t size = 0;
    uart_flush_input(s_cfg.uart_port);
    if (send_frame(RF_433_CMD_READ_VER_REQ, NULL, 0) != ESP_OK) {
        return false;
    }
    if (read_frame(resp, &size, sizeof(resp), 400) != RF_433_CMD_READ_VER_CONFIRM) {
        return false;
    }
    if (ver_out && ver_cap > 0) {
        size_t copy_len = (size < ver_cap - 1) ? size : (ver_cap - 1);
        if (copy_len > 0) {
            memcpy(ver_out, resp, copy_len);
        }
        ver_out[copy_len] = '\0';
    }
    return true;
}

static bool sync_baudrate(int target_baud)
{
    /* 1. 优先以目标波特率 (115200) 读版本 */
    uart_set_baudrate(s_cfg.uart_port, target_baud);
    if (probe_version(s_stats.version, sizeof(s_stats.version))) {
        ESP_LOGI(TAG, "433 module synced @ %d baud, ver='%s'", target_baud, s_stats.version);
        return true;
    }

    /* 2. 无应答则探测 9600，成功后下发切速命令统一改到 115200 */
    ESP_LOGI(TAG, "No 433 reply @ %d baud, probing 9600 baud...", target_baud);
    uart_set_baudrate(s_cfg.uart_port, 9600);
    if (!probe_version(s_stats.version, sizeof(s_stats.version))) {
        return false;
    }

    uint8_t baud_code = 0x00; /* 0x00 = 115200 */
    for (int i = 0; i < 3; i++) {
        (void)send_frame(RF_433_CMD_SET_BAUDRATE_REQ, &baud_code, 1);
        vTaskDelay(pdMS_TO_TICKS(80));
    }
    uart_set_baudrate(s_cfg.uart_port, target_baud);
    uart_flush_input(s_cfg.uart_port);

    if (probe_version(s_stats.version, sizeof(s_stats.version))) {
        ESP_LOGI(TAG, "433 module switched 9600 -> %d baud, ver='%s'", target_baud, s_stats.version);
    } else {
        ESP_LOGW(TAG, "Switched 433 to %d baud; verify reply pending", target_baud);
    }
    return true;
}

static void rf433_rx_task(void *pvParameters)
{
    (void)pvParameters;
    uint8_t buf[RF433_MAX_FRAME_SIZE];
    uint16_t size = 0;

    ESP_LOGI(TAG, "433 RX task started on UART%d", (int)s_cfg.uart_port);
    while (s_running) {
        rf_433_cmd_t cmd = read_frame(buf, &size, sizeof(buf), 150);
        if (cmd == RF_433_CMD_NULL) {
            continue;
        }
        switch (cmd) {
        case RF_433_CMD_RX_DATA_INDICATION:
            if (size > 0) {
                s_stats.rx_rf_packets++;
                if (s_cfg.rx_callback) {
                    s_cfg.rx_callback(buf, size, s_cfg.user_ctx);
                }
            }
            break;
        case RF_433_CMD_DEVICE_SET_INDICATION:
            s_stats.rx_rf_packets++;
            (void)send_frame(RF_433_CMD_DEVICE_STATUS_REP, NULL, 0);
            if (s_cfg.rx_callback) {
                s_cfg.rx_callback(buf, size, s_cfg.user_ctx);
            }
            break;
        case RF_433_CMD_DEVICE_STATUS_INDICATION:
            (void)send_frame(RF_433_CMD_DEVICE_STATUS_REP, NULL, 0);
            break;
        case RF_433_CMD_TEST_MODULE_INDICATION:
        case RF_433_CMD_TEST_MODULE_REP:
            ESP_LOGI(TAG, "433 self-test ACK (PASS)");
            break;
        default:
            ESP_LOGD(TAG, "433 async cmd=0x%04X len=%u", (unsigned)cmd, (unsigned)size);
            break;
        }
    }

    s_rx_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t rf_433_init(const rf_433_config_t *config)
{
    if (s_initialized) {
        return ESP_OK;
    }

    if (config) {
        s_cfg = *config;
    } else {
        rf_433_config_t def = RF_433_DEFAULT_CONFIG();
        s_cfg = def;
    }

    memset(&s_stats, 0, sizeof(s_stats));
    s_tx_mutex = xSemaphoreCreateMutex();
    if (!s_tx_mutex) {
        return ESP_ERR_NO_MEM;
    }

    /* 仅当显式配置了独立复位脚时才操作 GPIO (IBG3 默认 GPIO_NUM_NC，不触碰 IO1 RSET_4G) */
    if (s_cfg.pin_rst >= 0) {
        gpio_reset_pin(s_cfg.pin_rst);
        gpio_set_direction(s_cfg.pin_rst, GPIO_MODE_OUTPUT);
        gpio_set_level(s_cfg.pin_rst, 1);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    if (uart_is_driver_installed(s_cfg.uart_port)) {
        uart_driver_delete(s_cfg.uart_port);
    }

    gpio_reset_pin(s_cfg.pin_tx);
    gpio_reset_pin(s_cfg.pin_rx);
    gpio_set_pull_mode(s_cfg.pin_rx, GPIO_PULLUP_ONLY);

    uart_config_t uart_cfg = {
        .baud_rate = s_cfg.baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t ret = uart_driver_install(s_cfg.uart_port, RF433_BUF_SIZE * 2, RF433_BUF_SIZE, 0, NULL, 0);
    if (ret != ESP_OK) {
        goto fail;
    }
    ret = uart_param_config(s_cfg.uart_port, &uart_cfg);
    if (ret != ESP_OK) {
        goto fail_uart;
    }
    ret = uart_set_pin(s_cfg.uart_port, s_cfg.pin_tx, s_cfg.pin_rx,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK) {
        goto fail_uart;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Initializing 433 module (UART%d, TX=IO%d, RX=IO%d, target=%d bps)",
             (int)s_cfg.uart_port, (int)s_cfg.pin_tx, (int)s_cfg.pin_rx, s_cfg.baud_rate);

    if (!sync_baudrate(s_cfg.baud_rate)) {
        ESP_LOGW(TAG, "433 module not responding (check power/U15 Pin14 RST level/wiring)");
        s_stats.module_online = false;
        /* 保持 s_initialized=true，便于后续产测/重查或 deinit */
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t resp[RF433_MAX_FRAME_SIZE];
    uint16_t size = 0;

    /* 读取原生 DID */
    if (send_frame(RF_433_CMD_READ_DID_REQ, NULL, 0) == ESP_OK &&
        read_frame(resp, &size, sizeof(resp), 400) == RF_433_CMD_READ_DID_CONFIRM && size >= 6) {
        memcpy(s_stats.did, resp, 6);
        ESP_LOGI(TAG, "433 native DID: %02X%02X%02X%02X%02X%02X",
                 resp[0], resp[1], resp[2], resp[3], resp[4], resp[5]);
    }

    /* 写入目标 DID */
    uint8_t target_did[6];
    if (s_cfg.auto_did_from_mac) {
        uint8_t mac[6] = {0};
        (void)esp_read_mac(mac, ESP_MAC_WIFI_STA);
        target_did[0] = 0xAA;
        target_did[1] = 0xBB;
        memcpy(target_did + 2, mac + 2, 4);
    } else {
        memcpy(target_did, s_cfg.custom_did, 6);
    }
    memcpy(s_stats.did, target_did, 6);
    if (send_frame(RF_433_CMD_SET_DID_REQ, target_did, sizeof(target_did)) == ESP_OK) {
        (void)read_frame(resp, &size, sizeof(resp), 400);
    }

    /* 写入工作模式、接收信道与中心频点 */
    (void)send_frame(RF_433_CMD_SET_FUNC_MODE_REQ, &s_cfg.func_mode, 1);
    (void)read_frame(resp, &size, sizeof(resp), 300);
    (void)send_frame(RF_433_CMD_SET_RX_CHANNEL_REQ, &s_cfg.rx_channel, 1);
    (void)read_frame(resp, &size, sizeof(resp), 300);
    (void)send_frame(RF_433_CMD_SET_CENTER_FREQ_REQ, &s_cfg.center_freq, 1);
    (void)read_frame(resp, &size, sizeof(resp), 300);

    (void)rf_433_self_test();
    s_stats.module_online = true;

    s_running = true;
    if (xTaskCreate(rf433_rx_task, "rf_433_rx", 4096, NULL, 6, &s_rx_task) != pdPASS) {
        s_running = false;
        ESP_LOGE(TAG, "Failed to create 433 RX task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "433 module ONLINE (ver='%s', DID=%02X%02X%02X%02X%02X%02X)",
             s_stats.version,
             s_stats.did[0], s_stats.did[1], s_stats.did[2],
             s_stats.did[3], s_stats.did[4], s_stats.did[5]);
    return ESP_OK;

fail_uart:
    uart_driver_delete(s_cfg.uart_port);
fail:
    vSemaphoreDelete(s_tx_mutex);
    s_tx_mutex = NULL;
    s_initialized = false;
    return ret;
}

esp_err_t rf_433_deinit(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }
    s_running = false;
    for (int i = 0; i < 20 && s_rx_task != NULL; i++) {
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    if (uart_is_driver_installed(s_cfg.uart_port)) {
        uart_driver_delete(s_cfg.uart_port);
    }
    if (s_tx_mutex) {
        vSemaphoreDelete(s_tx_mutex);
        s_tx_mutex = NULL;
    }
    s_stats.module_online = false;
    s_initialized = false;
    return ESP_OK;
}

bool rf_433_is_online(void)
{
    return s_stats.module_online;
}

esp_err_t rf_433_send_rf(const uint8_t *data, uint16_t len)
{
    if (!data || len == 0 || len > 48) {
        return ESP_ERR_INVALID_ARG;
    }
    return send_frame(RF_433_CMD_TX_DATA_REQ, data, len);
}

esp_err_t rf_433_register_rx_callback(rf_433_rx_cb_t cb, void *user_ctx)
{
    s_cfg.rx_callback = cb;
    s_cfg.user_ctx = user_ctx;
    return ESP_OK;
}

esp_err_t rf_433_get_did(uint8_t did[6])
{
    if (!did) {
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(did, s_stats.did, 6);
    return ESP_OK;
}

esp_err_t rf_433_set_did(const uint8_t did[6])
{
    if (!did) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t ret = send_frame(RF_433_CMD_SET_DID_REQ, did, 6);
    if (ret == ESP_OK) {
        memcpy(s_stats.did, did, 6);
    }
    return ret;
}

esp_err_t rf_433_self_test(void)
{
    return send_frame(RF_433_CMD_TEST_MODULE_REQ, NULL, 0);
}

esp_err_t rf_433_get_stats(rf_433_stats_t *stats)
{
    if (!stats) {
        return ESP_ERR_INVALID_ARG;
    }
    *stats = s_stats;
    return ESP_OK;
}
