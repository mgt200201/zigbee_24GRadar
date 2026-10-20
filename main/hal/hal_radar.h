/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * HLK-LD2401C-P 24GHz 雷达 HAL
 * 有人状态取自模块 OUT 引脚; UART 用于原始数据诊断(协议解析后续可扩展)
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void hal_radar_init(void);

/* 当前是否检测到有人 (OUT 引脚电平, 已按有效电平换算) */
bool hal_radar_presence(void);

/* UART 原始字节诊断任务 (DEBUG 级别打印) */
void hal_radar_uart_task(void *arg);

#ifdef __cplusplus
}
#endif
