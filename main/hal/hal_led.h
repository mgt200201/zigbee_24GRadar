/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 状态 LED HAL — 单色 LED, 支持常亮/熄灭/闪烁
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void hal_led_init(void);

/* 常亮/熄灭 (高电平点亮) */
void hal_led_set(bool on);

/* 闪烁 (on_ms 亮 / off_ms 灭), 会打断当前闪烁 */
void hal_led_blink(uint32_t on_ms, uint32_t off_ms);

/* 停止闪烁并熄灭 */
void hal_led_blink_stop(void);

#ifdef __cplusplus
}
#endif
