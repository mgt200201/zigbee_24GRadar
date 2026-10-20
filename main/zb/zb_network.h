/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee Network — 网络状态机
 * Steering / Join 指示 / 超时 / 状态查询
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ZB_STEERING_TIMEOUT_MS    180000
#define ZB_NWK_CHECK_INTERVAL_MS  30000

/* ── 状态查询 ──────────────────────────────────────────────────── */
bool   zb_network_is_joined(void);
bool   zb_network_is_commissioning(void);

/* ── 操作：进入配网 (network steering) ─────────────────────────── */
void   zb_network_start_steering(void);

/* ── 信号处理器回调（由 zb_core 调用）──────────────────────────── */
void   zb_network_on_boot(bool factory_new);
void   zb_network_on_steering_ok(void);
void   zb_network_on_steering_fail(void);
void   zb_network_on_links_lost(void);
void   zb_network_on_leave(void);

/* ── 网络检查任务 ──────────────────────────────────────────────── */
void   zb_network_check_task(void *arg);

#ifdef __cplusplus
}
#endif