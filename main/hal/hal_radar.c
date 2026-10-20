/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * HLK-LD2401C-P 雷达驱动实现
 * OUT: 有人=高电平(默认), UART: 256000 8N1 原始数据
 */

#include "hal/hal_radar.h"
#include "product/product_config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "HAL_RADAR";

void hal_radar_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PIN_RADAR_OUT,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,   /* 模块未输出时保持低电平 */
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);

    const uart_config_t uart_cfg = {
        .baud_rate  = RADAR_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(RADAR_UART_PORT, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RADAR_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(RADAR_UART_PORT, PIN_RADAR_UART_TX, PIN_RADAR_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "init OUT=IO%d UART%d TX=IO%d RX=IO%d @%d",
             PIN_RADAR_OUT, RADAR_UART_PORT, PIN_RADAR_UART_TX,
             PIN_RADAR_UART_RX, RADAR_UART_BAUD);
}

bool hal_radar_presence(void)
{
    int level = gpio_get_level(PIN_RADAR_OUT);
#if RADAR_OUT_ACTIVE_HIGH
    return level != 0;
#else
    return level == 0;
#endif
}

/* 诊断用: 把模块 UART 原始字节以 DEBUG 级别打印, 便于后续补协议解析 */
void hal_radar_uart_task(void *arg)
{
    (void)arg;
    uint8_t buf[64];

    for (;;) {
        int n = uart_read_bytes(RADAR_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(100));
        if (n > 0) {
            char hex[3 * 16 + 1];
            int shown = (n > 16) ? 16 : n;
            for (int i = 0; i < shown; i++) {
                snprintf(&hex[i * 3], 4, "%02X ", buf[i]);
            }
            ESP_LOGD(TAG, "uart rx %d B: %s", n, hex);
        }
    }
}
