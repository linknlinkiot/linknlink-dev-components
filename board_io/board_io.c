/*
 * SPDX-FileCopyrightText: 2026 LinknLink Technologies Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "board_pins.h"
#include "board_io.h"

#if defined(BOARD_IO_PIN_RELAY) && defined(BOARD_IO_PIN_LED_WIFI)

static const char *TAG = "board_io";

#define BOARD_IO_BTN_LONG_PRESS_MS      5000
#define BOARD_LED_TICK_US            (250 * 1000)

static const gpio_num_t s_led_pins[BOARD_LED_MAX] = {
    [BOARD_LED_WIFI] = BOARD_IO_PIN_LED_WIFI,
    [BOARD_LED_4G]   = BOARD_IO_PIN_LED_4G,
    [BOARD_LED_JK]   = BOARD_IO_PIN_LED_JK,
};

static volatile board_led_mode_t s_led_modes[BOARD_LED_MAX] = {
    BOARD_LED_MODE_OFF,
    BOARD_LED_MODE_OFF,
    BOARD_LED_MODE_OFF,
};

static esp_timer_handle_t s_led_timer = NULL;
static uint32_t s_led_tick = 0;
static bool s_relay_on = false;
static bool s_initialized = false;
static board_factory_reset_cb_t s_reset_cb = NULL;

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_adc_cali = NULL;
static adc_channel_t s_adc_channel = ADC_CHANNEL_0;
static bool s_adc_cali_ok = false;

static void led_timer_cb(void *arg)
{
    (void)arg;
    s_led_tick++;

    for (int i = 0; i < BOARD_LED_MAX; i++) {
        bool on = false;
        switch (s_led_modes[i]) {
        case BOARD_LED_MODE_OFF:
            on = false;
            break;
        case BOARD_LED_MODE_ON:
            on = true;
            break;
        case BOARD_LED_MODE_BLINK_FAST:
            on = (s_led_tick % 2) == 0;
            break;
        case BOARD_LED_MODE_BLINK_SLOW:
            on = ((s_led_tick / 4) % 2) == 0;
            break;
        }
        /* 低电平点亮 */
        gpio_set_level(s_led_pins[i], on ? 0 : 1);
    }
}

static void button_task(void *pvParameters)
{
    (void)pvParameters;
    int pressed_ms = 0;
    bool triggered = false;

    while (1) {
        if (gpio_get_level(BOARD_IO_PIN_BTN_SW1) == 0) {
            if (pressed_ms == 0) {
                vTaskDelay(pdMS_TO_TICKS(30));
                if (gpio_get_level(BOARD_IO_PIN_BTN_SW1) != 0) {
                    continue;
                }
            }
            pressed_ms += 50;
            if (!triggered && pressed_ms >= BOARD_IO_BTN_LONG_PRESS_MS) {
                triggered = true;
                ESP_LOGW(TAG, "SW1 held >= %d ms, triggering factory reset!", BOARD_IO_BTN_LONG_PRESS_MS);
                if (s_reset_cb) {
                    s_reset_cb();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        } else {
            pressed_ms = 0;
            triggered = false;
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

static esp_err_t init_adc(void)
{
    adc_unit_t unit = ADC_UNIT_1;
    esp_err_t ret = adc_oneshot_io_to_channel(BOARD_IO_PIN_ADC, &unit, &s_adc_channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ADC io_to_channel failed for GPIO%d: %s", BOARD_IO_PIN_ADC, esp_err_to_name(ret));
        return ret;
    }

    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = unit,
    };
    ret = adc_oneshot_new_unit(&init_cfg, &s_adc_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_new_unit failed: %s", esp_err_to_name(ret));
        return ret;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_oneshot_config_channel(s_adc_handle, s_adc_channel, &chan_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_config_channel failed: %s", esp_err_to_name(ret));
        return ret;
    }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = unit,
        .chan = s_adc_channel,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_adc_cali) == ESP_OK) {
        s_adc_cali_ok = true;
    }
#endif
    ESP_LOGI(TAG, "ADC initialized on GPIO%d (unit=%d ch=%d cali=%s)",
             BOARD_IO_PIN_ADC, (int)unit, (int)s_adc_channel, s_adc_cali_ok ? "yes" : "no");
    return ESP_OK;
}

esp_err_t board_io_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    /* 1. 3 颗 LED（低电平点亮，默认熄灭） */
    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << BOARD_IO_PIN_LED_WIFI) |
                        (1ULL << BOARD_IO_PIN_LED_4G) |
                        (1ULL << BOARD_IO_PIN_LED_JK),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    for (int i = 0; i < BOARD_LED_MAX; i++) {
        gpio_set_level(s_led_pins[i], 1);
    }

    const esp_timer_create_args_t timer_args = {
        .callback = led_timer_cb,
        .name = "board_led",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_led_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_led_timer, BOARD_LED_TICK_US));

    /* 2. 交流继电器（高电平吸合，默认断开） */
    gpio_config_t relay_cfg = {
        .pin_bit_mask = (1ULL << BOARD_IO_PIN_RELAY),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&relay_cfg));
    board_io_set_relay(false);

    /* 3. SW1 按键（IO0，内部上拉） */
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << BOARD_IO_PIN_BTN_SW1),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));
    xTaskCreate(button_task, "board_btn", 3072, NULL, 6, NULL);

    /* 4. 外部 ADC1 (IO9) */
    (void)init_adc();

    s_initialized = true;
    ESP_LOGI(TAG, "Board hardware initialized (LED/Relay/SW1/ADC)");
    return ESP_OK;
}

void board_io_set_led(board_led_id_t id, board_led_mode_t mode)
{
    if (id < 0 || id >= BOARD_LED_MAX) {
        return;
    }
    s_led_modes[id] = mode;
    if (mode == BOARD_LED_MODE_OFF) {
        gpio_set_level(s_led_pins[id], 1);
    } else if (mode == BOARD_LED_MODE_ON) {
        gpio_set_level(s_led_pins[id], 0);
    }
}

void board_io_set_relay(bool on)
{
    s_relay_on = on;
    gpio_set_level(BOARD_IO_PIN_RELAY, on ? 1 : 0);
    /* JK-LED 逻辑暂未独立定义，默认跟随继电器开关状态 */
    board_io_set_led(BOARD_LED_JK, on ? BOARD_LED_MODE_ON : BOARD_LED_MODE_OFF);
}

bool board_io_get_relay(void)
{
    return s_relay_on;
}

esp_err_t board_io_adc_read_mv(int *out_mv, int *out_raw)
{
    if (!s_adc_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    int sum_raw = 0;
    const int samples = 4;
    for (int i = 0; i < samples; i++) {
        int raw = 0;
        esp_err_t ret = adc_oneshot_read(s_adc_handle, s_adc_channel, &raw);
        if (ret != ESP_OK) {
            return ret;
        }
        sum_raw += raw;
    }
    int avg_raw = sum_raw / samples;
    if (out_raw) {
        *out_raw = avg_raw;
    }
    if (out_mv) {
        if (s_adc_cali_ok && adc_cali_raw_to_voltage(s_adc_cali, avg_raw, out_mv) == ESP_OK) {
            return ESP_OK;
        }
        *out_mv = (avg_raw * 3300) / 4095;
    }
    return ESP_OK;
}

void board_io_register_reset_cb(board_factory_reset_cb_t cb)
{
    s_reset_cb = cb;
}

bool board_io_check_factory_entry(uint32_t window_ms)
{
    const uart_config_t cfg = {
        .baud_rate = BOARD_IO_FACTORY_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (uart_is_driver_installed(BOARD_IO_FACTORY_UART_NUM)) {
        uart_driver_delete(BOARD_IO_FACTORY_UART_NUM);
    }
    esp_err_t ret = uart_driver_install(BOARD_IO_FACTORY_UART_NUM, 1024, 0, 0, NULL, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Factory UART0 install failed: %s", esp_err_to_name(ret));
        return false;
    }
    ESP_ERROR_CHECK(uart_param_config(BOARD_IO_FACTORY_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(BOARD_IO_FACTORY_UART_NUM, BOARD_IO_FACTORY_PIN_TX, BOARD_IO_FACTORY_PIN_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    uart_flush_input(BOARD_IO_FACTORY_UART_NUM);

    ESP_LOGI(TAG, "Listening on UART0 (JP1 IO%d/IO%d) for AT#ATECAL -S (%lu ms window)...",
             BOARD_IO_FACTORY_PIN_TX, BOARD_IO_FACTORY_PIN_RX, (unsigned long)window_ms);

    char buf[128] = {0};
    size_t pos = 0;
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(window_ms);

    while (xTaskGetTickCount() < deadline) {
        uint8_t ch = 0;
        int n = uart_read_bytes(BOARD_IO_FACTORY_UART_NUM, &ch, 1, pdMS_TO_TICKS(20));
        if (n > 0) {
            if (pos < sizeof(buf) - 1) {
                buf[pos++] = (char)ch;
                buf[pos] = '\0';
            }
            if (strstr(buf, "AT#ATECAL -S") != NULL || strstr(buf, "AT#ATECAL\r") != NULL) {
                ESP_LOGW(TAG, "Detected factory entry command: %s", buf);
                const char *ack = "OK\r\n";
                uart_write_bytes(BOARD_IO_FACTORY_UART_NUM, ack, strlen(ack));
                return true;
            }
            if (ch == '\n' || pos >= sizeof(buf) - 2) {
                pos = 0;
                buf[0] = '\0';
            }
        }
    }

    /* 未进入产测：卸载 JP1 UART0，释放给正常业务态的 433 模组 (IO42/41) */
    uart_driver_delete(BOARD_IO_FACTORY_UART_NUM);
    ESP_LOGI(TAG, "No factory entry command; UART0 released for 433 module (IO%d/IO%d)",
             BOARD_IO_433_PIN_TX, BOARD_IO_433_PIN_RX);
    return false;
}

#else

esp_err_t board_io_init(void) { return ESP_ERR_NOT_SUPPORTED; }
void board_io_set_led(board_led_id_t id, board_led_mode_t mode) { (void)id; (void)mode; }
void board_io_set_relay(bool on) { (void)on; }
bool board_io_get_relay(void) { return false; }
esp_err_t board_io_adc_read_mv(int *out_mv, int *out_raw) { (void)out_mv; (void)out_raw; return ESP_ERR_NOT_SUPPORTED; }
void board_io_register_reset_cb(board_factory_reset_cb_t cb) { (void)cb; }
bool board_io_check_factory_entry(uint32_t window_ms) { (void)window_ms; return false; }

#endif
