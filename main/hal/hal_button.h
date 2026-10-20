/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Button HAL 驱动 — 单击/双击/长按检测
 * 通过回调注册解耦上层逻辑
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BTN_LONG_PRESS_MS      5000
#define BTN_SHORT_PRESS_MIN_MS 50
#define BTN_DOUBLE_CLICK_MS    800

typedef enum {
    BTN_EVENT_SINGLE_CLICK,
    BTN_EVENT_DOUBLE_CLICK,
    BTN_EVENT_LONG_PRESS,
} hal_button_event_t;

typedef void (*hal_button_cb_t)(hal_button_event_t event);

void hal_button_init(hal_button_cb_t callback);
void hal_button_task(void *pvParameters);

#ifdef __cplusplus
}
#endif