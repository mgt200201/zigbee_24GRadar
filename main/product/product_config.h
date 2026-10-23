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
#define SENSOR_LUX_REPORT_DELTA     100     /* MeasuredValue 变化超过该值才上报 */
#define SENSOR_LUX_REPORT_MIN_MS    5000    /* 两次光照上报最小间隔 */
#define SENSOR_LUX_REPORT_MAX_MS    300000  /* 光照最长静默上报间隔 */
#define SENSOR_TELEMETRY_MIN_MS     2000    /* 雷达遥测属性最短刷新间隔 */

/* 属性上报默认配置 (秒): 网关下发 Configure Reporting 后以网关参数为准 */
#define SENSOR_OCC_REPORT_MIN_S     1
#define SENSOR_OCC_REPORT_MAX_S     300
#define SENSOR_LUX_REPORT_MIN_S     (SENSOR_LUX_REPORT_MIN_MS / 1000)
#define SENSOR_LUX_REPORT_MAX_S     (SENSOR_LUX_REPORT_MAX_MS / 1000)

/* ── 雷达参数 (掉电保存在 NVS namespace "radar") ───────────────────
 * 对应《HLK-LD2401 串口通信协议 V1.00》2.2.3 / 2.2.7 的同名参数 */
#define RADAR_NVS_NAMESPACE         "radar"
#define RADAR_NVS_KEY_CFG           "cfg"

#define RADAR_GATE_MAX              8       /* 距离门 0~8 (每门约 0.75m) */
#define RADAR_GATE_MIN              2       /* 0x0060 最大距离门允许范围 2~8 */

#define RADAR_DEF_MAX_MOTION_GATE   8       /* 最大运动探测距离门 */
#define RADAR_DEF_MAX_STATIC_GATE   5       /* 最大静止探测距离门 (≈3.7m, 避免远处静止杂物) */
#define RADAR_DEF_UNMANNED_DELAY_S  5       /* 模块内部无人持续时间 (秒) */
#define RADAR_DEF_OCCUPIED_DELAY_S  0       /* 本机有人延时 (秒) */
#define RADAR_DEF_MOTION_SENS       50      /* 运动灵敏度 0~100 */
#define RADAR_DEF_STATIC_SENS       20      /* 静止灵敏度 0~100 (过高会把家具/墙面当人) */
#define RADAR_DEF_ENGINEERING       0       /* 工程模式默认关闭 */

#define RADAR_OFFLINE_TIMEOUT_MS    5000    /* 超过该时间无有效帧判定雷达掉线 */
#define RADAR_OFFLINE_CLEAR_MS      30000   /* 掉线后冻结多久判无人 (避免雷达坏了灯一直亮) */
#define RADAR_UNMANNED_DELAY_MAX_S  300     /* 无人持续时间上限, 防止网关写入过大值 */
#define RADAR_DEF_MAX_DISTANCE_CM   200     /* 探测范围默认 2m: 2m 内有人, 2m 外无人 */
#define RADAR_MAX_DISTANCE_MAX_CM   600     /* 探测范围上限 6m */
#define RADAR_CMD_ACK_TIMEOUT_MS    300     /* 等待模块 ACK 超时 */
#define RADAR_CFG_VERSION           5       /* NVS 参数版本, 与默认值不兼容时升级会重置 */

/* ── 雷达自定义簇 (Manufacturer Specific) ─────────────────────────
 * 标准 ZCL 没有"距离/能量/灵敏度"位置, 走厂商自定义簇, 不污染标准语义 */
#define ZB_CLUSTER_ID_RADAR_CUSTOM      0xFC11
#define ZB_ATTR_RADAR_TARGET_STATE      0x0000  /* U8  R  目标状态 */
#define ZB_ATTR_RADAR_MOVING_DISTANCE   0x0001  /* U16 R  运动距离 cm */
#define ZB_ATTR_RADAR_MOVING_ENERGY     0x0002  /* U8  R  运动能量 */
#define ZB_ATTR_RADAR_STATIC_DISTANCE   0x0003  /* U16 R  静止距离 cm */
#define ZB_ATTR_RADAR_STATIC_ENERGY     0x0004  /* U8  R  静止能量 */
#define ZB_ATTR_RADAR_DETECT_DISTANCE   0x0005  /* U16 R  探测距离 cm */
#define ZB_ATTR_RADAR_LIGHT_VALUE       0x0006  /* U8  R  光敏检测值(工程模式) */
#define ZB_ATTR_RADAR_OUT_STATE         0x0007  /* U8  R  OUT 脚输出状态 */
#define ZB_ATTR_RADAR_MAX_MOTION_GATE   0x0010  /* U8  RW 最大运动距离门 */
#define ZB_ATTR_RADAR_MAX_STATIC_GATE   0x0011  /* U8  RW 最大静止距离门 */
#define ZB_ATTR_RADAR_MOTION_SENS       0x0012  /* U8  RW 运动灵敏度 */
#define ZB_ATTR_RADAR_STATIC_SENS       0x0013  /* U8  RW 静止灵敏度 */
#define ZB_ATTR_RADAR_MAX_DISTANCE      0x0064  /* U16 RW 探测范围 cm (该距离内有人, 之外无人) */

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
