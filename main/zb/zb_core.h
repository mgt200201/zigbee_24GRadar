/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee Core — ZBOSS 栈 init / device register / signal handler / main loop
 */

#pragma once

#include <stdint.h>
#include "esp_zigbee_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ZB_PRIMARY_CHANNEL_MASK   ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK

/* ── 配网平台 & ED 配置 ─────────────────────────────────────────── */
#define INSTALLCODE_POLICY_ENABLE false
#define ED_AGING_TIMEOUT          ESP_ZB_ED_AGING_TIMEOUT_64MIN
#define ED_KEEP_ALIVE             3000

#define ZB_PLATFORM_RADIO_CONFIG()  { .radio_mode = ZB_RADIO_MODE_NATIVE }
#define ZB_PLATFORM_HOST_CONFIG()   { .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE }
#define ZB_ED_CONFIG()                                              \
    {                                                               \
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,                       \
        .install_code_policy = INSTALLCODE_POLICY_ENABLE,           \
        .nwk_cfg.zed_cfg = {                                        \
            .ed_timeout = ED_AGING_TIMEOUT,                         \
            .keep_alive = ED_KEEP_ALIVE,                            \
        },                                                          \
    }

/* ZBOSS 任务入口 (app_main 创建) */
void zb_task(void *arg);

#ifdef __cplusplus
}
#endif
