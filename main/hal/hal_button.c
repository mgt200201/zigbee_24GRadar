/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Button HAL 驱动实现
 * 支持单击、双击、长按(5s 进配网)，通过回调通知上层
 */

#include "hal/hal_button.h"
#include "product/product_config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "HAL_BTN";
static hal_button_cb_t s_callback;

void hal_button_init(hal_button_cb_t callback)
{
    s_callback = callback;
    ESP_LOGI(TAG, "GPIO%d init", PIN_BUTTON);
}

void hal_button_task(void *pvParameters)
{
    (void)pvParameters;

    gpio_config_t cfg = {
        .pin_bit_mask  = 1ULL << PIN_BUTTON,
        .mode          = GPIO_MODE_INPUT,
        .pull_up_en    = GPIO_PULLUP_ENABLE,
        .pull_down_en  = GPIO_PULLDOWN_DISABLE,
        .intr_type     = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);

    uint32_t press_start = 0, release_ms = 0;
    bool pressed = false, long_handled = false;
    int click_cnt = 0;

    while (1) {
        bool cur = (gpio_get_level(PIN_BUTTON) == 0);
        uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;

        if (cur && !pressed) {
            pressed = true;
            press_start = now;
            long_handled = false;
        } else if (!cur && pressed) {
            pressed = false;
            uint32_t dur = now - press_start;
            if (long_handled) {
                click_cnt = 0;
            } else if (dur >= BTN_SHORT_PRESS_MIN_MS && dur < BTN_LONG_PRESS_MS) {
                click_cnt++;
                release_ms = now;
            }
            long_handled = false;
        } else if (pressed && !long_handled) {
            if (now - press_start >= BTN_LONG_PRESS_MS) {
                long_handled = true;
                click_cnt = 0;
                if (s_callback) s_callback(BTN_EVENT_LONG_PRESS);
            }
        }

        if (click_cnt > 0 && !pressed) {
            if (now - release_ms > BTN_DOUBLE_CLICK_MS) {
                if (click_cnt >= 2) {
                    if (s_callback) s_callback(BTN_EVENT_DOUBLE_CLICK);
                } else {
                    if (s_callback) s_callback(BTN_EVENT_SINGLE_CLICK);
                }
                click_cnt = 0;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}