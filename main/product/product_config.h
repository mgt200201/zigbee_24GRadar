/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 产品硬件配置 — 引脚定义、传感器参数、上报阈值
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── 引脚定义 ───────────────────────────────────────────────────── */
#define PIN_LED_STATUS              13      /* 状态 LED (高电平点亮) */
#define PIN_BUTTON                  22      /* 按键, 低电平按下 */

/* BH1750FVI-TR 光照传感器 (I2C) */
#define PIN_I2C_SCL                 4
#define PIN_I2C_SDA                 5
#define BH1750_I2C_ADDR             0x23    /* ADDR 接地时为 0x23 */
#define BH1750_I2C_PORT             0
#define BH1750_I2C_FREQ_HZ          100000

/* HLK-LD2401C-P 24GHz 雷达模块
 * 模块 TX → ESP IO1 (ESP RX), 模块 RX → ESP IO0 (ESP TX), OUT → IO3 */
#define PIN_RADAR_UART_TX           0       /* ESP 的 TX, 接模块 RX */
#define PIN_RADAR_UART_RX           1       /* ESP 的 RX, 接模块 TX */
#define PIN_RADAR_OUT               3       /* 有人输出, 高电平有效 */
#define RADAR_UART_PORT             1
#define RADAR_UART_BAUD             256000
#define RADAR_OUT_ACTIVE_HIGH       1

/* ── Zigbee 端点 ─────────────────────────────────────────────────── */
#define ZB_ENDPOINT_MAIN            1
#define ZB_ENDPOINT_GW              1

/* ── 传感器采样/上报参数 ─────────────────────────────────────────── */
#define SENSOR_LUX_SAMPLE_MS        2000    /* 光照采样周期 */
#define SENSOR_PRESENCE_POLL_MS     100     /* 有人状态轮询周期 */
#define SENSOR_PRESENCE_DEBOUNCE_MS 300     /* 有人状态去抖 */
#define SENSOR_LUX_REPORT_DELTA     100     /* MeasuredValue 变化超过该值才上报 */
#define SENSOR_LUX_REPORT_MIN_MS    5000    /* 两次光照上报最小间隔 */
#define SENSOR_LUX_REPORT_MAX_MS    300000  /* 光照最长静默上报间隔 */

/* ── 配网指示 (LED 闪烁时序, ms) ─────────────────────────────────── */
#define PRODUCT_COMMISSION_ON_MS    500
#define PRODUCT_COMMISSION_OFF_MS   500

/* ── Zigbee OTA 身份 (必须与 OTA 镜像头 manufacturer/image_type 一致) ─
 * 0x1FFF 为未分配的测试厂商码; 正式量产请申请 Zigbee 厂商码。
 * image_type 与彩灯 (0x0001) 区分, 防止误刷。 */
#define PRODUCT_ZIGBEE_MANUFACTURER_CODE   0x1FFF
#define PRODUCT_OTA_IMAGE_TYPE             0x0002

/* ── 网关状态查询触发属性 ─────────────────────────────────────────── */
#define ZB_ATTR_STATUS_QUERY_TRIGGER   0x1FFF   /* Basic 集群自定义属性 */
#define ZB_STATUS_QUERY_VALID_CMD      129      /* 写入该值触发状态上报 */

#ifdef __cplusplus
}
#endif
