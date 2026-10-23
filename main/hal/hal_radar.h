/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * HLK-LD2401C-P 24GHz 雷达 HAL
 *
 * 参数分三层, 与商用产品一致:
 *   report  只读上报 (每帧刷新, 变化时由上层上报)
 *   config  可读写配置 (掉电保存在 NVS, 变更后异步下发到模块)
 *   presence 延时后的"有人/无人", 是产品对外的唯一开关量
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "product/product_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── 上报层: 最近一次有效帧的解析结果 (只读) ─────────────────────── */
typedef struct {
    bool     valid;                     /* 是否收到过有效上报帧 */
    bool     occupied;                  /* 本帧目标状态非 0 */
    uint8_t  target_state;              /* 0 无 / 1 运动 / 2 静止 / 3 运动+静止 */
    uint16_t moving_distance_cm;        /* 运动目标距离 */
    uint8_t  moving_energy;             /* 运动能量 0~100 */
    uint16_t static_distance_cm;        /* 静止目标距离 */
    uint8_t  static_energy;             /* 静止能量 0~100 */
    uint16_t detection_distance_cm;     /* 探测距离 */

    /* 以下字段仅工程模式帧有效 */
    bool     engineering;
    uint8_t  max_motion_gate;
    uint8_t  max_static_gate;
    uint8_t  motion_gate_energy[RADAR_GATE_MAX + 1];
    uint8_t  static_gate_energy[RADAR_GATE_MAX + 1];
    uint8_t  light_value;               /* 光敏检测值 0~255 */
    uint8_t  out_state;                 /* OUT 脚输出 0 无人 / 1 有人 */

    /* 诊断 */
    uint32_t frame_ok;                  /* 累计有效帧 */
    uint32_t frame_err;                 /* 累计坏帧 */
    uint32_t last_frame_ms;             /* 最近一次有效帧时间戳 */
} radar_report_t;

/* ── 配置层: 可读写参数 (掉电保存在 NVS "radar") ───────────────── */
typedef struct {
    uint8_t  max_motion_gate;           /* 最大运动距离门 2~8 */
    uint8_t  max_static_gate;           /* 最大静止距离门 2~8 */
    uint16_t unmanned_delay_s;          /* 模块内部无人持续时间 0~65535 s */
    uint16_t occupied_delay_s;          /* 本机有人延时 0~65535 s */
    uint8_t  motion_sens;               /* 运动灵敏度 0~100 (全距离门统一) */
    uint8_t  static_sens;               /* 静止灵敏度 0~100 (全距离门统一) */
    uint16_t max_distance_cm;           /* 探测范围: 该距离内算有人, 之外算无人 0~600 */
    bool     engineering;               /* 工程模式上报开关 */
} radar_config_t;

/* ── 生命周期 ──────────────────────────────────────────────────── */

void hal_radar_init(void);

/* ── 上报层 ────────────────────────────────────────────────────── */

/* 最近一次上报结果, 未收到数据时 valid=false */
void hal_radar_get_report(radar_report_t *out);

/* ── 状态层 ────────────────────────────────────────────────────── */

/* 周期调用 (100ms 级): 更新有人状态机 / 掉线判定 / 配置下发 */
void hal_radar_process(void);

/* 延时后的有人状态 (产品对外唯一开关量) */
bool hal_radar_presence(void);

/* ── 配置层 ────────────────────────────────────────────────────── */

void      hal_radar_get_cfg(radar_config_t *out);
/* 校验 + 存 NVS + 置脏标记; 实际下发由 hal_radar_process() 异步完成 */
esp_err_t hal_radar_set_cfg(const radar_config_t *cfg);
/* 立即下发当前配置 (使能配置/写参数/结束配置三步), 阻塞至多约 1.5s */
bool      hal_radar_sync_config(void);
void      hal_radar_factory_reset(void);

/* ── UART 接收 + 协议解析任务 ──────────────────────────────────── */

void hal_radar_uart_task(void *arg);

#ifdef __cplusplus
}
#endif
