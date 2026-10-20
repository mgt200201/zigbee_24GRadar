/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 状态 LED HAL 实现 — GPIO 输出 + 闪烁任务
 */

#include "hal/hal_led.h"
#include "product/product_config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>

static const char *TAG = "HAL_LED";

static TaskHandle_t s_blink_task;
/* 按键/网络/ZBOSS 上下文都可能调用 blink/stop, 句柄需保护 */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static void led_write(bool on)
{
    gpio_set_level(PIN_LED_STATUS, on ? 1 : 0);
}

static void blink_task(void *arg)
{
    uint32_t *p = (uint32_t *)arg;
    uint32_t on_ms = p[0], off_ms = p[1];
    free(p);
    for (;;) {
        led_write(true);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        led_write(false);
        vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
}

void hal_led_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PIN_LED_STATUS,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    led_write(false);
    ESP_LOGI(TAG, "init GPIO%d", PIN_LED_STATUS);
}

void hal_led_set(bool on)
{
    hal_led_blink_stop();
    led_write(on);
}

void hal_led_blink(uint32_t on_ms, uint32_t off_ms)
{
    hal_led_blink_stop();

    uint32_t *p = malloc(2 * sizeof(uint32_t));
    if (p == NULL) {
        ESP_LOGE(TAG, "blink: malloc failed");
        return;
    }
    p[0] = on_ms;
    p[1] = off_ms;

    TaskHandle_t h = NULL;
    if (xTaskCreate(blink_task, "led_blink", 2048, p, 4, &h) != pdPASS) {
        free(p);
        ESP_LOGE(TAG, "blink: task create failed");
        return;
    }
    portENTER_CRITICAL(&s_mux);
    s_blink_task = h;
    portEXIT_CRITICAL(&s_mux);
}

void hal_led_blink_stop(void)
{
    TaskHandle_t h = NULL;
    portENTER_CRITICAL(&s_mux);
    h = s_blink_task;
    s_blink_task = NULL;
    portEXIT_CRITICAL(&s_mux);
    if (h) {
        vTaskDelete(h);
    }
    led_write(false);
}
