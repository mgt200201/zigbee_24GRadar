/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 传感器状态 — 光照(BH1750) / 有人(24G 雷达) 的采集与 ZCL 同步上报
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void zb_sensor_init(void);

/* 采样任务: 轮询雷达 OUT 与 BH1750, 变化时调度到 ZBOSS 上下文上报 */
void zb_sensor_task(void *arg);

/* 把当前值写入 ZCL 属性 (上电/入网/网关 0x1FFF 查询时调用) */
void zb_sensor_store_to_zcl(void);

/* 把雷达遥测 (状态/距离/能量/光敏) 刷入自定义簇属性 (仅在 ZBOSS 上下文调用) */
void zb_sensor_store_radar_to_zcl(void);

/* 主动向网关上报光照与有人状态 (仅在 ZBOSS 上下文调用) */
void zb_sensor_report_state(void);

/* lux → ZCL MeasuredValue (10000*log10(lux)+1) */
uint16_t zb_sensor_lux_to_zcl(float lux);

uint16_t zb_sensor_get_lux_mv(void);
bool     zb_sensor_is_occupied(void);

#ifdef __cplusplus
}
#endif
