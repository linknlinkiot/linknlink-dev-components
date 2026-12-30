/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include "lwip/inet.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_netif_defaults.h"
#include "esp_netif_ppp.h"
#include "esp_timer.h"
#include "esp_modem_api.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_private/esp_gpio_reserve.h"
#include "esp_random.h"

#include "board_pins.h"
#include "board_io.h"
#include "modem_4g.h"

static const char *TAG = "modem_4g";

bool _4G_Connected = false;
char _4G_ErrorReason[128] = "Initializing...";

static bool s_4g_init_failed = false;
static EventGroupHandle_t s_event_group = NULL;
static const int CONNECT_BIT = BIT0;
static const int DISCONNECT_BIT = BIT1;

#define ML307_CLOUD_PROBE_ADDR          "223.5.5.5"   // 阿里云 DNS
#define ML307_CLOUD_PROBE_PORT          53
#define ML307_FALLBACK_PROBE_ADDR       "114.114.114.114"
#define ML307_FALLBACK_PROBE_PORT       53
#define ML307_PROBE_TIMEOUT_MS          6000
#define ML307_PROBE_PERIOD_MS           30000
#define ML307_PROBE_MAX_FAILURES        3

#define ML307_PWRKEY_ACTIVE_MS          1500
#define ML307_RESET_ACTIVE_MS           400
#define ML307_MODEM_BOOT_WAIT_MS        3500
#define ML307_MODEM_RESET_WAIT_MS       1500
#define ML307_AT_PROBE_ATTEMPTS         12
#define ML307_AT_PROBE_TIMEOUT_MS       250
#define ML307_SIM_QUERY_ATTEMPTS        10
#define ML307_SIM_QUERY_TIMEOUT_MS      1000

static TaskHandle_t s_ppp_task_handle = NULL;
static esp_netif_t *s_4g_netif = NULL;
static int s_rssi = -1;
static int s_ber = -1;
static int s_modem_uart_baud = BOARD_IO_4G_UART_BAUD;
static int s_modem_tx_pin = BOARD_IO_4G_PIN_TXD;
static int s_modem_rx_pin = BOARD_IO_4G_PIN_RXD;

typedef enum {
    ML307_AT_SYNC_SUCCESS = 0,
    ML307_AT_SYNC_NO_RESPONSE,
    ML307_AT_SYNC_UART_ERROR,
} ml307_at_sync_result_t;

/* ==================== 4G 状态指示灯控制 ==================== */
static void modem_4g_led_init(void)
{
    /* LED2 (4G-LED, IO15) 统一由 board_io 初始化和定时器驱动 */
    board_io_set_led(BOARD_LED_4G, BOARD_LED_MODE_BLINK_FAST);
}

static void modem_4g_set_led(bool on)
{
    board_io_set_led(BOARD_LED_4G, on ? BOARD_LED_MODE_ON : BOARD_LED_MODE_BLINK_SLOW);
}

/* ==================== 硬件引脚安全初始化与状态检测 ==================== */
static void modem_4g_hw_pins_init(void)
{
    // 1. 初始化 RESET 引脚 (IO1): 经 1k 电阻驱动 Q7 NPN 三极管基极
    // 初始置低 -> Q7 截止 -> 模组 RESET_N 被上拉保持 3.3V (不复位)
    gpio_config_t rst_conf = {
        .pin_bit_mask = (1ULL << BOARD_IO_4G_PIN_RESET),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&rst_conf);
    gpio_set_level(BOARD_IO_4G_PIN_RESET, 0);

    // 2. 初始化 PWRKEY 引脚 (IO16): 初始配置为输入高阻态 (High-Z)
    // 依靠模组内部上拉保持高电平，绝不主动输出 3.3V 强高电平以免倒灌损坏 1.8V 域
    gpio_config_t pwr_conf = {
        .pin_bit_mask = (1ULL << BOARD_IO_4G_PIN_PWRKEY),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&pwr_conf);

    // 3. 指示灯初始化
    modem_4g_led_init();
}

/**
 * @brief 打印十六进制 Dump
 */
static void print_hexdump(const char *prefix, const uint8_t *data, size_t len)
{
    if (len == 0 || data == NULL) {
        ESP_LOGI(TAG, "%s [ (0 字节) ]", prefix);
        return;
    }
    char hex_str[128] = {0};
    size_t offset = 0;
    for (size_t i = 0; i < len && i < 32; i++) {
        offset += snprintf(hex_str + offset, sizeof(hex_str) - offset, "%02X ", data[i]);
    }
    if (len > 32) {
        snprintf(hex_str + offset, sizeof(hex_str) - offset, "... (%u B)", (unsigned)len);
    }
    ESP_LOGI(TAG, "%s [ %s]", prefix, hex_str);
}

/**
 * @brief 延时硬件电气深度探测 (确保 USB 控制台已连接)
 */
static void run_4g_electrical_diagnostics(void)
{
    ESP_LOGI(TAG, "==========================================================");
    ESP_LOGI(TAG, ">>> [4G 模组硬件电气状态探测报告] <<<");

    // 确保复位已释放
    gpio_set_direction(BOARD_IO_4G_PIN_RESET, GPIO_MODE_OUTPUT);
    gpio_set_level(BOARD_IO_4G_PIN_RESET, 0);

    // 测量 IO39 (4G-RXD1), IO40 (4G-TXD1), IO16 (PWRKEY), IO45 (CK-SIM)
    // 注意: IO1 保持为输出 0 (Q7 截止释放复位)，不测输入以防误触发复位拉低 RESET_N
    const gpio_num_t pins[] = { BOARD_IO_4G_PIN_RXD, BOARD_IO_4G_PIN_TXD, BOARD_IO_4G_PIN_PWRKEY, BOARD_IO_4G_PIN_SIM_DET };
    const char *names[] = { "IO39 (4G-RXD1)", "IO40 (4G-TXD1)", "IO16 (PWRKEY  )", "IO45 (CK-SIM  )" };
    const int num_test_pins = 4;

    int pd_lvls[4], pu_lvls[4], fl_lvls[4];

    for (int i = 0; i < num_test_pins; i++) {
        // 下拉测量
        gpio_reset_pin(pins[i]);
        gpio_set_direction(pins[i], GPIO_MODE_INPUT);
        gpio_set_pull_mode(pins[i], GPIO_PULLDOWN_ONLY);
        vTaskDelay(pdMS_TO_TICKS(10));
        pd_lvls[i] = gpio_get_level(pins[i]);

        // 上拉测量
        gpio_set_pull_mode(pins[i], GPIO_PULLUP_ONLY);
        vTaskDelay(pdMS_TO_TICKS(10));
        pu_lvls[i] = gpio_get_level(pins[i]);

        // 浮空测量
        gpio_set_pull_mode(pins[i], GPIO_FLOATING);
        vTaskDelay(pdMS_TO_TICKS(10));
        fl_lvls[i] = gpio_get_level(pins[i]);
    }

    ESP_LOGI(TAG, "----------------------------------------------------------");
    ESP_LOGI(TAG, " 管脚标号          | 下拉电平 | 上拉电平 | 浮空电平 | 电气推论");
    ESP_LOGI(TAG, "-------------------+----------+----------+----------+-----------------");
    for (int i = 0; i < num_test_pins; i++) {
        const char *inference = "悬空 / 高阻";
        if (pd_lvls[i] == 1) {
            inference = "外部主动驱动高电平 (3.3V) [信号有效!]";
        } else if (pu_lvls[i] == 0) {
            inference = "外部强下拉接地 (0V)";
        } else if (fl_lvls[i] == 1 && pd_lvls[i] == 0) {
            inference = "外部弱上拉 (1.8V~3.3V)";
        }
        ESP_LOGI(TAG, " %-17s |    %d     |    %d     |    %d     | %s",
                 names[i], pd_lvls[i], pu_lvls[i], fl_lvls[i], inference);
    }
    ESP_LOGI(TAG, "----------------------------------------------------------");

    // 主动推挽电平驱动能力测试 (排查硬件引脚是否被短路至 GND 或 VCC)
    ESP_LOGI(TAG, ">>> [主动推挽驱动测试] 验证 ESP32 对 4G 模组控制线的驱动能力...");
    const gpio_num_t drive_pins[] = { BOARD_IO_4G_PIN_RXD, BOARD_IO_4G_PIN_TXD, BOARD_IO_4G_PIN_PWRKEY, BOARD_IO_4G_PIN_RESET };
    const char *drive_names[] = { "IO39 (4G-RXD1)", "IO40 (4G-TXD1)", "IO16 (PWRKEY  )", "IO1  (RSET_4G )" };

    for (int i = 0; i < 4; i++) {
        gpio_reset_pin(drive_pins[i]);
        gpio_set_direction(drive_pins[i], GPIO_MODE_INPUT_OUTPUT);

        gpio_set_level(drive_pins[i], 0);
        vTaskDelay(pdMS_TO_TICKS(5));
        int read_low = gpio_get_level(drive_pins[i]);

        gpio_set_level(drive_pins[i], 1);
        vTaskDelay(pdMS_TO_TICKS(5));
        int read_high = gpio_get_level(drive_pins[i]);

        ESP_LOGI(TAG, "  %s: 输出 0 读回=%d | 输出 1 读回=%d -> %s",
                 drive_names[i], read_low, read_high,
                 (read_low == 0 && read_high == 1) ? "[正常] 可自由推挽输出" :
                 (read_high == 0) ? "[异常] 无法拉高 (可能短路接地 GND!)" : "[异常] 无法拉低");
    }
    ESP_LOGI(TAG, "----------------------------------------------------------");

    // 关键分析判定
    if (pd_lvls[0] == 1) {
        ESP_LOGI(TAG, ">>> [硬件状态] IO39(4G-RXD1) 处于高电平! 说明 U6 电平转换芯片已激活，ML307 1.8V VDD_EXT 正常输出!");
    } else {
        ESP_LOGW(TAG, ">>> [硬件状态] IO39(4G-RXD1) 为低电平! 说明 ML307 可能处于关机态 (VDD_EXT 无 1.8V)，需要发出 PWRKEY 开机脉冲。");
    }

    // 恢复 GPIO1 为输出 0 (释放复位)
    gpio_set_direction(BOARD_IO_4G_PIN_RESET, GPIO_MODE_OUTPUT);
    gpio_set_level(BOARD_IO_4G_PIN_RESET, 0);

    // 恢复 GPIO16 为输入高阻
    gpio_set_direction(BOARD_IO_4G_PIN_PWRKEY, GPIO_MODE_INPUT);

    ESP_LOGI(TAG, "==========================================================");
}

/**
 * @brief 检测 4G 模组 VDD_EXT / U6 是否处于供电激活状态
 */
static bool modem_4g_check_is_powered(void)
{
    if (!uart_is_driver_installed(BOARD_IO_4G_UART_NUM)) {
        gpio_reset_pin(BOARD_IO_4G_PIN_RXD);
        gpio_set_direction(BOARD_IO_4G_PIN_RXD, GPIO_MODE_INPUT);
        gpio_set_pull_mode(BOARD_IO_4G_PIN_RXD, GPIO_PULLDOWN_ONLY);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    int rx_level = gpio_get_level(BOARD_IO_4G_PIN_RXD);
    return (rx_level == 1);
}

void modem_4g_power_on(void)
{
    ESP_LOGI(TAG, ">>> [PWRKEY 控制] 正在向 ML307 发送硬件开机脉冲...");

    // 配置为推挽输出 0 (拉低)，下拉 1500ms
    gpio_reset_pin(BOARD_IO_4G_PIN_PWRKEY);
    gpio_set_direction(BOARD_IO_4G_PIN_PWRKEY, GPIO_MODE_OUTPUT);
    gpio_set_level(BOARD_IO_4G_PIN_PWRKEY, 0);
    vTaskDelay(pdMS_TO_TICKS(ML307_PWRKEY_ACTIVE_MS));

    // 释放拉低: 切换为输入高阻态 (High-Z)，依靠模组内部上拉恢复
    gpio_set_direction(BOARD_IO_4G_PIN_PWRKEY, GPIO_MODE_INPUT);
    ESP_LOGI(TAG, ">>> [PWRKEY 控制] PWRKEY 已释放，等待模组供电就绪 (最长 %d ms)...", ML307_MODEM_BOOT_WAIT_MS);

    bool powered = false;
    TickType_t start_tick = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start_tick) < pdMS_TO_TICKS(ML307_MODEM_BOOT_WAIT_MS)) {
        if (modem_4g_check_is_powered()) {
            powered = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (!powered) {
        powered = modem_4g_check_is_powered();
    }

    ESP_LOGI(TAG, ">>> [开机结果] ML307 模组供电状态: %s (IO39=%d, 等待 %lu ms)",
             powered ? "已开机激活 (VDD_EXT 1.8V 正常)" : "仍未开机 (请检查 3.8V 供电轨)",
             powered ? 1 : 0,
             (unsigned long)pdTICKS_TO_MS(xTaskGetTickCount() - start_tick));
}

void modem_4g_reset(void)
{
    ESP_LOGI(TAG, ">>> [RESET 控制] 驱动 Q7 导通拉低 RESET_N 进行硬件复位...");
    gpio_set_direction(BOARD_IO_4G_PIN_RESET, GPIO_MODE_OUTPUT);
    gpio_set_level(BOARD_IO_4G_PIN_RESET, 1); // Q7 导通，拉低 RESET_N
    vTaskDelay(pdMS_TO_TICKS(ML307_RESET_ACTIVE_MS));

    gpio_set_level(BOARD_IO_4G_PIN_RESET, 0); // Q7 截止，释放复位
    ESP_LOGI(TAG, ">>> [RESET 控制] RESET_N 已释放，等待模组就绪 (最长 %d ms)...", ML307_MODEM_RESET_WAIT_MS);

    TickType_t start_tick = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start_tick) < pdMS_TO_TICKS(ML307_MODEM_RESET_WAIT_MS)) {
        if (modem_4g_check_is_powered()) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ==================== UART 底层驱动维护 ==================== */
static void modem_4g_uart_cleanup(void)
{
    if (uart_is_driver_installed(BOARD_IO_4G_UART_NUM)) {
        uart_wait_tx_done(BOARD_IO_4G_UART_NUM, pdMS_TO_TICKS(50));
        uart_driver_delete(BOARD_IO_4G_UART_NUM);
    }
    // 撤销 GPIO 占位，避免驱动重复安装时报 GPIO busy 警告
    esp_gpio_revoke(1ULL << s_modem_tx_pin);
    esp_gpio_revoke(1ULL << s_modem_rx_pin);
}

static bool modem_4g_uart_start(int tx_pin, int rx_pin, int baud_rate)
{
    modem_4g_uart_cleanup();

    s_modem_tx_pin = tx_pin;
    s_modem_rx_pin = rx_pin;
    s_modem_uart_baud = baud_rate;

    gpio_reset_pin((gpio_num_t)tx_pin);
    gpio_reset_pin((gpio_num_t)rx_pin);
    gpio_set_pull_mode((gpio_num_t)rx_pin, GPIO_PULLUP_ONLY);

    uart_config_t uart_config = {
        .baud_rate = baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t ret = uart_driver_install(BOARD_IO_4G_UART_NUM, 4096, 2048, 0, NULL, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UART driver install failed: %s", esp_err_to_name(ret));
        return false;
    }

    ret = uart_param_config(BOARD_IO_4G_UART_NUM, &uart_config);
    if (ret != ESP_OK) {
        modem_4g_uart_cleanup();
        return false;
    }

    ret = uart_set_pin(BOARD_IO_4G_UART_NUM, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK) {
        modem_4g_uart_cleanup();
        return false;
    }

    return true;
}

/* ==================== AT 命令同步与嗅探 ==================== */
static int modem_4g_uart_read_until(uint8_t *buf, size_t buf_size, uint32_t timeout_ms,
                                      const char *const *terminators, size_t num_terminators)
{
    if (!buf || buf_size < 2 || !uart_is_driver_installed(BOARD_IO_4G_UART_NUM)) {
        return 0;
    }

    size_t total = 0;
    TickType_t start_tick = xTaskGetTickCount();
    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    TickType_t last_rx_tick = start_tick;
    const TickType_t idle_ticks = pdMS_TO_TICKS(30);

    buf[0] = '\0';

    while (total < buf_size - 1) {
        TickType_t now = xTaskGetTickCount();
        if ((now - start_tick) >= timeout_ticks) {
            break;
        }

        TickType_t remaining = timeout_ticks - (now - start_tick);
        TickType_t wait_ticks = pdMS_TO_TICKS(20);
        if (wait_ticks > remaining) {
            wait_ticks = remaining;
        }

        int n = uart_read_bytes(BOARD_IO_4G_UART_NUM, buf + total, buf_size - 1 - total, wait_ticks);
        if (n > 0) {
            total += (size_t)n;
            buf[total] = '\0';
            last_rx_tick = xTaskGetTickCount();

            for (size_t i = 0; i < num_terminators; i++) {
                if (terminators[i] && strstr((const char *)buf, terminators[i]) != NULL) {
                    return (int)total;
                }
            }
        } else if (total > 0 && (xTaskGetTickCount() - last_rx_tick) >= idle_ticks) {
            break;
        }
    }

    buf[total] = '\0';
    return (int)total;
}

static bool modem_4g_at_probe(char *response, size_t response_size, int max_attempts, uint32_t timeout_ms)
{
    if (!response || response_size < 2 || !uart_is_driver_installed(BOARD_IO_4G_UART_NUM)) {
        return false;
    }

    static const char *const terminators[] = {"OK", "RDY", "READY", "ERROR"};

    for (int retry = 1; retry <= max_attempts; ++retry) {
        memset(response, 0, response_size);
        uart_flush(BOARD_IO_4G_UART_NUM);

        uart_write_bytes(BOARD_IO_4G_UART_NUM, "AT\r\n", 4);
        int len = modem_4g_uart_read_until((uint8_t *)response, response_size, timeout_ms,
                                             terminators, sizeof(terminators) / sizeof(terminators[0]));
        if (len > 0) {
            if (strstr(response, "OK") != NULL || strstr(response, "RDY") != NULL || strstr(response, "READY") != NULL) {
                ESP_LOGI(TAG, ">>> [4G AT SYNC] 成功收到模组 AT 应答 (TX=IO%d, RX=IO%d @ %d baud, 第 %d 次尝试)",
                         s_modem_tx_pin, s_modem_rx_pin, s_modem_uart_baud, retry);
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return false;
}

static ml307_at_sync_result_t modem_4g_at_sync(char *response, size_t response_size)
{
    const struct {
        int baud;
        int attempts;
        uint32_t timeout_ms;
    } baud_options[] = {
        {BOARD_IO_4G_UART_BAUD,          ML307_AT_PROBE_ATTEMPTS, ML307_AT_PROBE_TIMEOUT_MS},
        {BOARD_IO_4G_UART_FALLBACK_BAUD, 2,                       200},
    };

    for (size_t i = 0; i < sizeof(baud_options) / sizeof(baud_options[0]); i++) {
        ESP_LOGI(TAG, ">>> [4G AT] 连接串口 TX=IO%d, RX=IO%d @ %d bps...",
                 BOARD_IO_4G_PIN_TXD, BOARD_IO_4G_PIN_RXD, baud_options[i].baud);
        if (!modem_4g_uart_start(BOARD_IO_4G_PIN_TXD, BOARD_IO_4G_PIN_RXD, baud_options[i].baud)) {
            continue;
        }

        if (modem_4g_at_probe(response, response_size, baud_options[i].attempts, baud_options[i].timeout_ms)) {
            return ML307_AT_SYNC_SUCCESS;
        }
    }
    return ML307_AT_SYNC_NO_RESPONSE;
}

static bool modem_4g_check_sim_ready(uint8_t *response, size_t response_size)
{
    static const char *const terminators[] = {"OK", "ERROR"};

    for (int query = 1; query <= ML307_SIM_QUERY_ATTEMPTS; ++query) {
        uart_flush(BOARD_IO_4G_UART_NUM);
        uart_write_bytes(BOARD_IO_4G_UART_NUM, "AT+CPIN?\r\n", 10);
        memset(response, 0, response_size);
        int len = modem_4g_uart_read_until(response, response_size, ML307_SIM_QUERY_TIMEOUT_MS,
                                             terminators, sizeof(terminators) / sizeof(terminators[0]));
        if (len > 0) {
            ESP_LOGI(TAG, "CPIN check (%d/%d): %s", query, ML307_SIM_QUERY_ATTEMPTS, (char *)response);
            if (strstr((char *)response, "+CPIN: READY") != NULL) {
                ESP_LOGI(TAG, "SIM card is READY!");
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    return false;
}

/* ==================== PPP 拨号诊断辅助 ==================== */
static void modem_4g_log_modem_diag(esp_modem_dce_t *dce)
{
    static const char *const diag_cmds[] = {
        "AT+CMEE=2",
        "AT+CEREG?",
        "AT+CGDCONT?",
        "AT+CGACT?",
        "AT+CGPADDR",
    };

    for (size_t i = 0; i < sizeof(diag_cmds) / sizeof(diag_cmds[0]); i++) {
        char response[128] = {0};
        esp_err_t err = esp_modem_at(dce, diag_cmds[i], response, 1000);
        ESP_LOGI(TAG, "Modem Diag [%s] (%s): %s",
                 diag_cmds[i], esp_err_to_name(err), response[0] ? response : "(empty)");
    }
}

static void modem_4g_probe_raw_ppp_dial(uint8_t *resp_buf, size_t resp_size)
{
    static const struct {
        const char *cmd;
        uint32_t timeout_ms;
    } raw_cmds[] = {
        { "AT+CMEE=2\r\n",     500  },
        { "AT+CEREG?\r\n",     500  },
        { "AT+CGDCONT?\r\n",   500  },
        { "AT+CGACT?\r\n",     500  },
        { "ATD*99#\r\n",       2500 },
        { "ATD*99***1#\r\n",   2500 },
        { "AT+MIPCALL?\r\n",   500  },
    };

    if (!resp_buf || resp_size < 2) {
        return;
    }
    if (!modem_4g_uart_start(s_modem_tx_pin, s_modem_rx_pin, s_modem_uart_baud)) {
        ESP_LOGE(TAG, "PPP Raw Probe: failed to re-open UART");
        return;
    }

    ESP_LOGI(TAG, "================ [PPP 原始 AT 拨号诊断] ================");
    for (size_t i = 0; i < sizeof(raw_cmds) / sizeof(raw_cmds[0]); i++) {
        uart_flush(BOARD_IO_4G_UART_NUM);
        uart_write_bytes(BOARD_IO_4G_UART_NUM, raw_cmds[i].cmd, strlen(raw_cmds[i].cmd));
        memset(resp_buf, 0, resp_size);
        int len = uart_read_bytes(BOARD_IO_4G_UART_NUM, resp_buf, resp_size - 1,
                                  pdMS_TO_TICKS(raw_cmds[i].timeout_ms));
        if (len > 0) {
            resp_buf[len] = '\0';
            ESP_LOGI(TAG, "Raw AT [%.*s] -> (%d B): %s",
                     (int)(strlen(raw_cmds[i].cmd) - 2), raw_cmds[i].cmd, len, (char *)resp_buf);
            print_hexdump("  HEX", resp_buf, len);
            if (strstr((char *)resp_buf, "CONNECT") != NULL) {
                ESP_LOGI(TAG, ">>> 模组支持 PPP 拨号并已返回 CONNECT! (退出数据态准备下轮测试)");
                vTaskDelay(pdMS_TO_TICKS(1100));
                uart_write_bytes(BOARD_IO_4G_UART_NUM, "+++", 3);
                vTaskDelay(pdMS_TO_TICKS(1100));
            }
        } else {
            ESP_LOGW(TAG, "Raw AT [%.*s] -> (无响应 / 超时 %u ms)",
                     (int)(strlen(raw_cmds[i].cmd) - 2), raw_cmds[i].cmd,
                     (unsigned)raw_cmds[i].timeout_ms);
        }
    }
    ESP_LOGI(TAG, "========================================================");
    modem_4g_uart_cleanup();
}

/* ==================== 数据链路检测与事件监听 ==================== */
static bool modem_4g_tcp_probe_endpoint(esp_netif_t *netif, const char *address, uint16_t port)
{
    char ifname[IFNAMSIZ] = {0};
    struct ifreq iface = {0};
    struct sockaddr_in peer = {0};
    struct timeval timeout = {
        .tv_sec = ML307_PROBE_TIMEOUT_MS / 1000,
        .tv_usec = (ML307_PROBE_TIMEOUT_MS % 1000) * 1000,
    };
    fd_set write_fds;
    int fd = -1;
    int flags;
    int error = 0;
    socklen_t error_len = sizeof(error);
    bool connected = false;

    if (!netif || esp_netif_get_netif_impl_name(netif, ifname) != ESP_OK || ifname[0] == '\0') {
        return false;
    }

    fd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (fd < 0) {
        return false;
    }

    strncpy(iface.ifr_name, ifname, sizeof(iface.ifr_name) - 1);
    if (setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, &iface, sizeof(iface)) != 0) {
        close(fd);
        return false;
    }

    flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        close(fd);
        return false;
    }

    peer.sin_family = AF_INET;
    peer.sin_port = htons(port);
    if (inet_aton(address, &peer.sin_addr) == 0) {
        close(fd);
        return false;
    }

    if (connect(fd, (struct sockaddr *)&peer, sizeof(peer)) == 0) {
        connected = true;
        close(fd);
        return true;
    }
    if (errno != EINPROGRESS) {
        close(fd);
        return false;
    }

    FD_ZERO(&write_fds);
    FD_SET(fd, &write_fds);
    if (select(fd + 1, NULL, &write_fds, NULL, &timeout) > 0 &&
        FD_ISSET(fd, &write_fds) &&
        getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &error_len) == 0 &&
        error == 0) {
        connected = true;
    }

    close(fd);
    return connected;
}

static bool modem_4g_data_path_available(esp_netif_t *netif)
{
    return modem_4g_tcp_probe_endpoint(netif, ML307_CLOUD_PROBE_ADDR, ML307_CLOUD_PROBE_PORT) ||
           modem_4g_tcp_probe_endpoint(netif, ML307_FALLBACK_PROBE_ADDR, ML307_FALLBACK_PROBE_PORT);
}

static void on_ip_event(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_id == IP_EVENT_PPP_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        esp_netif_dns_info_t dns_info;

        ESP_LOGI(TAG, "========================================");
        ESP_LOGI(TAG, "4G Modem Connected to PPP Server (Got IP)");
        ESP_LOGI(TAG, "IP      : " IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Netmask : " IPSTR, IP2STR(&event->ip_info.netmask));
        ESP_LOGI(TAG, "Gateway : " IPSTR, IP2STR(&event->ip_info.gw));
        if (esp_netif_get_dns_info(event->esp_netif, 0, &dns_info) == ESP_OK) {
            ESP_LOGI(TAG, "DNS1    : " IPSTR, IP2STR(&dns_info.ip.u_addr.ip4));
        }
        if (esp_netif_get_dns_info(event->esp_netif, 1, &dns_info) == ESP_OK) {
            ESP_LOGI(TAG, "DNS2    : " IPSTR, IP2STR(&dns_info.ip.u_addr.ip4));
        }
        ESP_LOGI(TAG, "========================================");

        if (s_event_group) {
            xEventGroupSetBits(s_event_group, CONNECT_BIT);
        }
        _4G_Connected = true;
        _4G_ErrorReason[0] = '\0';
        modem_4g_set_led(true);
    } else if (event_id == IP_EVENT_PPP_LOST_IP) {
        ESP_LOGW(TAG, "4G Modem Disconnected from PPP Server!");
        if (s_event_group) {
            xEventGroupSetBits(s_event_group, DISCONNECT_BIT);
        }
        _4G_Connected = false;
        modem_4g_set_led(false);
    }
}

static void on_ppp_status_event(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if ((event_id > NETIF_PPP_ERRORNONE && event_id < NETIF_PP_PHASE_OFFSET) ||
        event_id == NETIF_PPP_CONNECT_FAILED) {
        ESP_LOGW(TAG, "PPP error event: %" PRId32, event_id);
        if (s_event_group) {
            xEventGroupSetBits(s_event_group, DISCONNECT_BIT);
        }
        _4G_Connected = false;
        modem_4g_set_led(false);
    }
}

/* ==================== 4G PPP 主任务 ==================== */
static void modem_4g_ppp_task(void *pvParameters)
{
    esp_modem_dce_t *dce = NULL;
    uint8_t *resp_buf = NULL;
    bool ip_handler_registered = false;
    bool ppp_handler_registered = false;

    board_io_set_led(BOARD_LED_4G, BOARD_LED_MODE_BLINK_FAST);
    ESP_LOGI(TAG, "Starting 4G Cat.1 (ML307) PPP Task...");

    xEventGroupClearBits(s_event_group, CONNECT_BIT | DISCONNECT_BIT);
    s_4g_init_failed = false;

    // 1. 注册网络事件
    esp_err_t ret = esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &on_ip_event, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register PPP IP event handler: %s", esp_err_to_name(ret));
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "PPP event handler registration failed");
        goto __exit;
    }
    ip_handler_registered = true;

    // 2. 准备 AT 缓冲区
    resp_buf = (uint8_t *)malloc(256);
    if (!resp_buf) {
        ESP_LOGE(TAG, "Unable to allocate AT buffer");
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "AT buffer alloc failed");
        goto __exit;
    }

    // 3. 检测模组供电状态并同步 AT（若未开机则直接发送 PWRKEY 脉冲，避免无效串口等待）
    ml307_at_sync_result_t sync_res = ML307_AT_SYNC_NO_RESPONSE;
    if (modem_4g_check_is_powered()) {
        ESP_LOGI(TAG, ">>> [启动流程] 检测到模组已上电 (IO39=1)，直接同步 AT...");
        sync_res = modem_4g_at_sync((char *)resp_buf, 256);
    } else {
        ESP_LOGI(TAG, ">>> [启动流程] 检测到模组未开机 (IO39=0)，立即执行硬件开机...");
        modem_4g_power_on();
        sync_res = modem_4g_at_sync((char *)resp_buf, 256);
    }

    // 若已上电或刚开机后仍无应答，执行一次硬件复位 + 必要时再次开机
    if (sync_res != ML307_AT_SYNC_SUCCESS) {
        ESP_LOGW(TAG, ">>> [恢复流程] AT 未应答，执行硬件复位 (RESET_N)...");
        modem_4g_uart_cleanup();
        modem_4g_reset();
        if (!modem_4g_check_is_powered()) {
            modem_4g_power_on();
        }
        sync_res = modem_4g_at_sync((char *)resp_buf, 256);
    }

    if (sync_res != ML307_AT_SYNC_SUCCESS) {
        ESP_LOGE(TAG, ">>> 4G 模组串口通信同步失败! 运行硬件电气诊断报告...");
        modem_4g_uart_cleanup();
        run_4g_electrical_diagnostics();
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "UART AT Sync Failed");
        goto __exit;
    }

    // 4. 检查 SIM 卡状态 (AT+CPIN?)
    ESP_LOGI(TAG, "Checking SIM card status (AT+CPIN?)...");
    if (!modem_4g_check_sim_ready(resp_buf, 256)) {
        ESP_LOGE(TAG, "SIM card not ready or missing!");
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "SIM card not ready (AT+CPIN)");
        goto __exit;
    }

    // 5. 读取模组固件版本与识别号 (ATI)
    static const char *const ati_terminators[] = {"OK", "ERROR"};
    uart_flush(BOARD_IO_4G_UART_NUM);
    uart_write_bytes(BOARD_IO_4G_UART_NUM, "ATI\r\n", 5);
    memset(resp_buf, 0, 256);
    int len = modem_4g_uart_read_until(resp_buf, 256, 300, ati_terminators, 2);
    if (len > 0) {
        ESP_LOGI(TAG, "4G Module Info:\n%s", (char *)resp_buf);
    }

    // 关闭普通串口驱动，将 UART 移交给 esp_modem
    modem_4g_uart_cleanup();

    // 7. 确保 TCP/IP 网络协议栈已初始化并创建 PPP 网络接口
    ret = esp_netif_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize esp_netif: %s", esp_err_to_name(ret));
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "esp_netif_init failed");
        goto __exit;
    }
    esp_netif_config_t netif_ppp_config = ESP_NETIF_DEFAULT_PPP();
    s_4g_netif = esp_netif_new(&netif_ppp_config);
    assert(s_4g_netif != NULL);

    esp_netif_ppp_config_t ppp_config = {
        .ppp_phase_event_enabled = true,
        .ppp_error_event_enabled = true,
#ifdef CONFIG_LWIP_ENABLE_LCP_ECHO
        .ppp_lcp_echo_disabled = false,
#endif
    };
    esp_netif_ppp_set_params(s_4g_netif, &ppp_config);

    // 8. 初始化 esp_modem
    esp_modem_dte_config_t dte_config = ESP_MODEM_DTE_DEFAULT_CONFIG();
    dte_config.dte_buffer_size = 2048;
    dte_config.uart_config.tx_io_num = s_modem_tx_pin;
    dte_config.uart_config.rx_io_num = s_modem_rx_pin;
    dte_config.uart_config.baud_rate = s_modem_uart_baud;
    dte_config.uart_config.rx_buffer_size = 8192;
    dte_config.uart_config.tx_buffer_size = 2048;

    esp_modem_dce_config_t dce_config = ESP_MODEM_DCE_DEFAULT_CONFIG(""); // 自动 APN

    ESP_LOGI(TAG, "Creating esp_modem instance (UART%d, TX=%d, RX=%d @ %d)...",
             BOARD_IO_4G_UART_NUM, s_modem_tx_pin, s_modem_rx_pin, s_modem_uart_baud);
    dce = esp_modem_new_dev(ESP_MODEM_DCE_GENERIC, &dte_config, &dce_config, s_4g_netif);
    if (!dce) {
        ESP_LOGE(TAG, "Failed to create esp_modem DCE device");
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "esp_modem device creation failed");
        goto __exit;
    }

    ret = esp_event_handler_register(NETIF_PPP_STATUS, ESP_EVENT_ANY_ID,
                                     &on_ppp_status_event, s_4g_netif);
    if (ret == ESP_OK) {
        ppp_handler_registered = true;
    }

    // 9. 驻网与信号检测 (AT+CSQ, AT+CEREG, AT+CGATT)
    ESP_LOGI(TAG, "Checking LTE cellular network registration...");
    bool attached = false;
    for (int i = 0; i < 30; i++) {
        char response[128] = {0};

        esp_modem_at(dce, "AT+CSQ", response, 1000);
        ESP_LOGI(TAG, "Network Diag [CSQ]  : %s", response);

        memset(response, 0, sizeof(response));
        esp_modem_at(dce, "AT+CGATT?", response, 1000);
        if (strstr(response, "+CGATT: 1")) {
            attached = true;
            ESP_LOGI(TAG, "Module is successfully attached to LTE GPRS!");
            break;
        }

        if (i > 15) {
            esp_modem_at(dce, "AT+CGATT=1", response, 1000);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    if (!attached) {
        ESP_LOGW(TAG, "Module not attached to LTE network yet, proceeding to dial anyway...");
    }

    if (esp_modem_get_signal_quality(dce, &s_rssi, &s_ber) == ESP_OK) {
        ESP_LOGI(TAG, "Cached Signal Quality: RSSI=%d, BER=%d", s_rssi, s_ber);
    }

    modem_4g_log_modem_diag(dce);

    // 10. 切换至数据模式进行 PPP 拨号
    ESP_LOGI(TAG, "Switching modem to PPP DATA mode (Dial-up)...");
    ret = esp_modem_set_mode(dce, ESP_MODEM_MODE_DATA);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_modem_set_mode(DATA) failed: %s", esp_err_to_name(ret));
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "PPP Dial-up failed");
        esp_modem_destroy(dce);
        dce = NULL;
        modem_4g_probe_raw_ppp_dial(resp_buf, 256);
        goto __exit;
    }

    // 11. 等待获取 IP 地址 (最长等待 60 秒)
    ESP_LOGI(TAG, "Waiting for IP address from carrier...");
    EventBits_t bits = xEventGroupWaitBits(s_event_group, CONNECT_BIT | DISCONNECT_BIT,
                                           pdFALSE, pdFALSE, pdMS_TO_TICKS(60000));
    if (bits & CONNECT_BIT) {
        ESP_LOGI(TAG, ">>> 4G Cellular Connection Established! <<<");

        int probe_failures = 0;
        while (1) {
            bits = xEventGroupWaitBits(s_event_group, DISCONNECT_BIT, pdTRUE, pdFALSE,
                                       pdMS_TO_TICKS(ML307_PROBE_PERIOD_MS));
            if (bits & DISCONNECT_BIT) {
                ESP_LOGW(TAG, "PPP disconnected, initiating recovery...");
                snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "PPP disconnected");
                break;
            }

            if (modem_4g_data_path_available(s_4g_netif)) {
                if (probe_failures != 0) {
                    ESP_LOGI(TAG, "4G cloud data path recovered");
                }
                probe_failures = 0;
            } else {
                probe_failures++;
                ESP_LOGW(TAG, "4G data path probe failed (%d/%d)", probe_failures, ML307_PROBE_MAX_FAILURES);
                if (probe_failures >= ML307_PROBE_MAX_FAILURES) {
                    _4G_Connected = false;
                    modem_4g_set_led(false);
                    snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "4G TCP data path probe failed");
                    ESP_LOGE(TAG, "Restarting 4G modem due to data path failure...");
                    break;
                }
            }
        }
    } else {
        ESP_LOGE(TAG, "Failed to get IP address from 4G carrier within timeout!");
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "PPP IP acquisition timeout");
    }

__exit:
    modem_4g_set_led(false);
    if (ip_handler_registered) {
        esp_event_handler_unregister(IP_EVENT, ESP_EVENT_ANY_ID, &on_ip_event);
    }
    if (ppp_handler_registered) {
        esp_event_handler_unregister(NETIF_PPP_STATUS, ESP_EVENT_ANY_ID, &on_ppp_status_event);
    }
    if (dce) {
        esp_modem_destroy(dce);
        dce = NULL;
    }
    if (s_4g_netif) {
        esp_netif_destroy(s_4g_netif);
        s_4g_netif = NULL;
    }
    if (resp_buf) {
        free(resp_buf);
        resp_buf = NULL;
    }
    modem_4g_uart_cleanup();

    _4G_Connected = false;
    s_4g_init_failed = true;
    s_ppp_task_handle = NULL;
    ESP_LOGI(TAG, "4G task exited. Cooldown 60s before retry.");
    vTaskDelete(NULL);
}

/* ==================== 外部公共接口 ==================== */
esp_err_t modem_4g_init(void)
{
    modem_4g_hw_pins_init();

    if (!s_event_group) {
        s_event_group = xEventGroupCreate();
        if (!s_event_group) {
            s_4g_init_failed = true;
            snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "Event group create failed");
            return ESP_ERR_NO_MEM;
        }
    }

    if (s_ppp_task_handle) {
        ESP_LOGW(TAG, "4G task already running");
        return ESP_OK;
    }

    BaseType_t ret = xTaskCreate(modem_4g_ppp_task, "4g_ppp", 1024 * 6, NULL, 5, &s_ppp_task_handle);
    if (ret != pdPASS) {
        s_4g_init_failed = true;
        snprintf(_4G_ErrorReason, sizeof(_4G_ErrorReason), "Create 4G task failed");
        return ESP_FAIL;
    }

    return ESP_OK;
}

void modem_4g_check(void)
{
    static TickType_t s_fail_tick = 0;

    if (s_4g_init_failed) {
        if (s_fail_tick == 0) {
            s_fail_tick = xTaskGetTickCount() | 1;
            ESP_LOGW(TAG, "4G in failure state, cooldown 60s before retry...");
        }

        if ((xTaskGetTickCount() - s_fail_tick) > pdMS_TO_TICKS(60000)) {
            s_fail_tick = 0;
            s_4g_init_failed = false;
            ESP_LOGI(TAG, "Retrying 4G initialization now...");
            modem_4g_init();
        }
    } else {
        s_fail_tick = 0;
    }
}

bool modem_4g_is_connected(void)
{
    return _4G_Connected;
}

const char *modem_4g_get_error_reason(void)
{
    return _4G_ErrorReason;
}

bool modem_4g_get_signal(int *rssi, int *ber)
{
    if (s_rssi == -1) {
        return false;
    }
    if (rssi) *rssi = s_rssi;
    if (ber)  *ber  = s_ber;
    return true;
}

esp_netif_t *modem_4g_get_netif(void)
{
    return s_4g_netif;
}
