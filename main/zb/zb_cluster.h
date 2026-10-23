/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee Cluster — 构建 Basic / Identify / Illuminance / Occupancy / OTA 集群
 */

#pragma once

#include "esp_zigbee_core.h"
#include "ha/esp_zigbee_ha_standard.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_zb_cluster_list_t *zb_cluster_build(void);
esp_zb_ep_list_t *zb_cluster_register_endpoint(esp_zb_cluster_list_t *cluster_list);

/* 触发 Identify — 向网关发送 identify 命令 */
void zb_identify_trigger(uint16_t seconds);

/* 为库默认创建的属性补 REPORTING/WRITE 访问位(端点注册后、栈启动前调用) */
void zb_cluster_enable_attr_reporting(void);

/* 注册本地上报信息(默认 min/max/delta)并启动上报; 网关 Configure Reporting 可覆盖 */
void zb_cluster_setup_reporting(void);

#ifdef __cplusplus
}
#endif
