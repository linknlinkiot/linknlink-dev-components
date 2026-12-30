/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "board_pins.h"
#include "rs485_bus.h"

#if defined(BOARD_IO_RS485A_PIN_TX) && defined(BOARD_IO_RS485B_PIN_TX)

static const char *TAG = "rs485_bus";

#define RS485_RX_BUF_SIZE           2048
#define RS485_TX_BUF_SIZE           0
#define RS485_GUARD_MS              25U
#define RS485_TX_SETTLE_MS          3U
#define RS485_LOCK_MIN_TIMEOUT_MS   2000U

typedef struct {
    gpio_num_t tx_pin;
    gpio_num_t rx_pin;
    gpio_num_t de_pin;
} rs485_port_pins_t;

static const rs485_port_pins_t s_port_pins[RS485_PORT_MAX] = {
    [RS485_PORT_A] = { BOARD_IO_RS485A_PIN_TX, BOARD_IO_RS485A_PIN_RX, BOARD_IO_RS485A_PIN_DE_RE },
    [RS485_PORT_B] = { BOARD_IO_RS485B_PIN_TX, BOARD_IO_RS485B_PIN_RX, BOARD_IO_RS485B_PIN_DE_RE },
};

static SemaphoreHandle_t s_mutex = NULL;
static bool s_initialized = false;
static TaskHandle_t s_owner = NULL;
static uint32_t s_owner_depth = 0;
static uint64_t s_last_end_us = 0;
static rs485_line_cfg_t s_active_cfg;
static bool s_active_valid = false;
static rs485_port_stats_t s_stats[RS485_PORT_MAX];

static uart_parity_t to_uart_parity(rs485_parity_t p)
{
    switch (p) {
    case RS485_PARITY_EVEN: return UART_PARITY_EVEN;
    case RS485_PARITY_ODD:  return UART_PARITY_ODD;
    default:                     return UART_PARITY_DISABLE;
    }
}

static bool line_framing_equal(const rs485_line_cfg_t *a, const rs485_line_cfg_t *b)
{
    return a->baud_rate == b->baud_rate &&
           a->data_bits == b->data_bits &&
           a->parity == b->parity &&
           a->stop_bits == b->stop_bits;
}

static void park_port_rx_idle(rs485_port_t port)
{
    const rs485_port_pins_t *p = &s_port_pins[port];
    /* 断开 UART RTS 映射后将 DE/RE 拉低，确保未选中收发器处于高阻接收态，绝不争用总线 */
    gpio_reset_pin(p->de_pin);
    gpio_set_direction(p->de_pin, GPIO_MODE_OUTPUT);
    gpio_set_level(p->de_pin, 0);

    gpio_reset_pin(p->tx_pin);
    gpio_set_direction(p->tx_pin, GPIO_MODE_OUTPUT);
    gpio_set_level(p->tx_pin, 1);
}

static esp_err_t apply_port_pins(rs485_port_t port)
{
    const rs485_port_pins_t *p = &s_port_pins[port];
    esp_err_t ret = uart_set_pin(BOARD_IO_RS485_BUS_UART, p->tx_pin, p->rx_pin, p->de_pin, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = uart_set_mode(BOARD_IO_RS485_BUS_UART, UART_MODE_RS485_HALF_DUPLEX);
    if (ret != ESP_OK) {
        return ret;
    }
    return uart_set_rx_timeout(BOARD_IO_RS485_BUS_UART, 3);
}

static esp_err_t apply_line_framing(const rs485_line_cfg_t *cfg)
{
    uart_config_t ucfg = {
        .baud_rate = (int)cfg->baud_rate,
        .data_bits = (cfg->data_bits == 7) ? UART_DATA_7_BITS : UART_DATA_8_BITS,
        .parity = to_uart_parity(cfg->parity),
        .stop_bits = (cfg->stop_bits == 2) ? UART_STOP_BITS_2 : UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 122,
        .source_clk = UART_SCLK_DEFAULT,
    };
    return uart_param_config(BOARD_IO_RS485_BUS_UART, &ucfg);
}

esp_err_t rs485_bus_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }
    s_mutex = xSemaphoreCreateRecursiveMutex();
    if (!s_mutex) {
        return ESP_ERR_NO_MEM;
    }

    memset(s_stats, 0, sizeof(s_stats));
    park_port_rx_idle(RS485_PORT_A);
    park_port_rx_idle(RS485_PORT_B);

    if (uart_is_driver_installed(BOARD_IO_RS485_BUS_UART)) {
        uart_driver_delete(BOARD_IO_RS485_BUS_UART);
    }

    esp_err_t ret = uart_driver_install(BOARD_IO_RS485_BUS_UART, RS485_RX_BUF_SIZE, RS485_TX_BUF_SIZE, 0, NULL, 0);
    if (ret != ESP_OK) {
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
        return ret;
    }

    rs485_line_cfg_t init_cfg = RS485_DEFAULT_MODBUS_CFG(RS485_PORT_A);
    ret = apply_line_framing(&init_cfg);
    if (ret == ESP_OK) {
        ret = apply_port_pins(RS485_PORT_A);
    }
    if (ret != ESP_OK) {
        uart_driver_delete(BOARD_IO_RS485_BUS_UART);
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
        return ret;
    }

    s_active_cfg = init_cfg;
    s_active_valid = true;
    s_initialized = true;
    ESP_LOGI(TAG, "Dual RS-485 bus arbiter ready on UART%d (PortA=IO5/6/7, PortB=IO18/8/17)",
             (int)BOARD_IO_RS485_BUS_UART);
    return ESP_OK;
}

esp_err_t rs485_bus_deinit(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }
    park_port_rx_idle(RS485_PORT_A);
    park_port_rx_idle(RS485_PORT_B);
    if (uart_is_driver_installed(BOARD_IO_RS485_BUS_UART)) {
        uart_driver_delete(BOARD_IO_RS485_BUS_UART);
    }
    if (s_mutex) {
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
    }
    s_active_valid = false;
    s_owner = NULL;
    s_owner_depth = 0;
    s_initialized = false;
    return ESP_OK;
}

bool rs485_bus_begin(const rs485_line_cfg_t *cfg, uint32_t lock_timeout_ms)
{
    if (!cfg || cfg->port >= RS485_PORT_MAX || cfg->baud_rate == 0) {
        return false;
    }
    if (!s_initialized && rs485_bus_init() != ESP_OK) {
        return false;
    }

    uint32_t wait_ms = (lock_timeout_ms < RS485_LOCK_MIN_TIMEOUT_MS) ? RS485_LOCK_MIN_TIMEOUT_MS : lock_timeout_ms;
    TaskHandle_t self = xTaskGetCurrentTaskHandle();
    if (xSemaphoreTakeRecursive(s_mutex, pdMS_TO_TICKS(wait_ms)) != pdTRUE) {
        return false;
    }

    bool nested = (s_owner == self && s_owner_depth > 0);
    if (!nested) {
        uint64_t now_us = (uint64_t)esp_timer_get_time();
        uint64_t guard_us = (uint64_t)RS485_GUARD_MS * 1000ULL;
        if (s_last_end_us != 0 && now_us < s_last_end_us + guard_us) {
            uint32_t rem_ms = (uint32_t)((s_last_end_us + guard_us - now_us + 999ULL) / 1000ULL);
            vTaskDelay(pdMS_TO_TICKS(rem_ms));
        }
        uart_flush_input(BOARD_IO_RS485_BUS_UART);
        s_owner = self;
        s_owner_depth = 0;
    }
    s_owner_depth++;

    bool need_port = !s_active_valid || (s_active_cfg.port != cfg->port);
    bool need_frame = !s_active_valid || !line_framing_equal(&s_active_cfg, cfg);

    if (need_port || need_frame) {
        (void)uart_wait_tx_done(BOARD_IO_RS485_BUS_UART, pdMS_TO_TICKS(500));
        if (need_port) {
            /* 严格隔离旧端口收发器 */
            if (s_active_valid) {
                park_port_rx_idle(s_active_cfg.port);
            }
            if (apply_port_pins(cfg->port) != ESP_OK) {
                s_stats[cfg->port].errors++;
                goto rollback;
            }
        }
        if (need_frame) {
            if (apply_line_framing(cfg) != ESP_OK) {
                s_stats[cfg->port].errors++;
                goto rollback;
            }
        }
        s_active_cfg = *cfg;
        s_active_valid = true;
        uart_flush_input(BOARD_IO_RS485_BUS_UART);
    }
    return true;

rollback:
    s_owner_depth--;
    if (s_owner_depth == 0) {
        s_owner = NULL;
    }
    xSemaphoreGiveRecursive(s_mutex);
    return false;
}

void rs485_bus_end(void)
{
    if (!s_mutex || s_owner != xTaskGetCurrentTaskHandle() || s_owner_depth == 0) {
        return;
    }
    s_owner_depth--;
    if (s_owner_depth > 0) {
        xSemaphoreGiveRecursive(s_mutex);
        return;
    }
    (void)uart_wait_tx_done(BOARD_IO_RS485_BUS_UART, pdMS_TO_TICKS(1000));
    vTaskDelay(pdMS_TO_TICKS(RS485_TX_SETTLE_MS));
    s_last_end_us = (uint64_t)esp_timer_get_time();
    s_owner = NULL;
    xSemaphoreGiveRecursive(s_mutex);
}

int rs485_bus_transceive(const rs485_line_cfg_t *cfg,
                              const uint8_t *tx, size_t tx_len,
                              uint8_t *rx, size_t rx_cap,
                              uint32_t timeout_ms)
{
    if (!cfg || cfg->port >= RS485_PORT_MAX || !tx || tx_len == 0) {
        return -1;
    }
    if (!rs485_bus_begin(cfg, timeout_ms)) {
        s_stats[cfg->port].errors++;
        return -1;
    }

    uart_flush_input(BOARD_IO_RS485_BUS_UART);
    int written = uart_write_bytes(BOARD_IO_RS485_BUS_UART, (const char *)tx, tx_len);
    if (written != (int)tx_len) {
        s_stats[cfg->port].errors++;
        rs485_bus_end();
        return -1;
    }
    (void)uart_wait_tx_done(BOARD_IO_RS485_BUS_UART, pdMS_TO_TICKS(timeout_ms + 200));
    s_stats[cfg->port].tx_packets++;
    s_stats[cfg->port].tx_bytes += (uint32_t)written;

    int total = 0;
    if (rx && rx_cap > 0) {
        /* 首字节等待 timeout_ms；收到首字节后按波特率留足帧内字节间隔 */
        uint32_t inter_byte_ms = (cfg->baud_rate <= 2400) ? 60U :
                                 (cfg->baud_rate <= 4800) ? 35U : 20U;
        int n = uart_read_bytes(BOARD_IO_RS485_BUS_UART, rx, rx_cap, pdMS_TO_TICKS(timeout_ms));
        if (n > 0) {
            total = n;
            while ((size_t)total < rx_cap) {
                n = uart_read_bytes(BOARD_IO_RS485_BUS_UART, rx + total, rx_cap - (size_t)total,
                                    pdMS_TO_TICKS(inter_byte_ms));
                if (n <= 0) {
                    break;
                }
                total += n;
            }
            s_stats[cfg->port].rx_packets++;
            s_stats[cfg->port].rx_bytes += (uint32_t)total;
        }
    }

    rs485_bus_end();
    return total;
}

esp_err_t rs485_bus_get_stats(rs485_port_t port, rs485_port_stats_t *out)
{
    if (port >= RS485_PORT_MAX || !out) {
        return ESP_ERR_INVALID_ARG;
    }
    *out = s_stats[port];
    return ESP_OK;
}

#else

esp_err_t rs485_bus_init(void) { return ESP_ERR_NOT_SUPPORTED; }
esp_err_t rs485_bus_deinit(void) { return ESP_OK; }
bool rs485_bus_begin(const rs485_line_cfg_t *cfg, uint32_t lock_timeout_ms) { (void)cfg; (void)lock_timeout_ms; return false; }
void rs485_bus_end(void) {}
int rs485_bus_transceive(const rs485_line_cfg_t *cfg, const uint8_t *tx, size_t tx_len,
                         uint8_t *rx, size_t rx_cap, uint32_t timeout_ms)
{
    (void)cfg; (void)tx; (void)tx_len; (void)rx; (void)rx_cap; (void)timeout_ms;
    return -1;
}
esp_err_t rs485_bus_get_stats(rs485_port_t port, rs485_port_stats_t *out) { (void)port; (void)out; return ESP_ERR_NOT_SUPPORTED; }

#endif
