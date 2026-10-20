/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 产品信息层 — 品牌/型号/版本/序列号 纯数据定义
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── 品牌 & 型号 ─────────────────────────────────────────────────── */
#define PRODUCT_BRAND_NAME           "XiaoNian"
#define PRODUCT_MODEL_NAME           "RADAR-01"
#define PRODUCT_FULL_NAME            "XiaoNian 24G Radar Sensor"

/* ── 版本号 ──────────────────────────────────────────────────────── */
/* 硬件版本 (HW Version): 电路板/硬件迭代号, 硬件改动时递增 */
#define PRODUCT_HW_VERSION_MAJOR     1
#define PRODUCT_HW_VERSION_MINOR     0
#define PRODUCT_HW_VERSION_REVISION  0
#define PRODUCT_HW_VERSION_STRING    "1.0.0"

/* 固件版本 (FW Version): 唯一真源。升级时只改这 4 行即可。
 * 构建时 CMakeLists.txt 解析 PRODUCT_FW_VERSION_STRING 写入镜像的 esp_app_desc,
 * OTA 打包脚本 gen_zigbee_ota.py 也读取同一个宏, 无需 git tag。
 * 注意: 每次 OTA 升级版本必须严格递增, 否则设备端拒绝。 */
#define PRODUCT_FW_VERSION_MAJOR     1
#define PRODUCT_FW_VERSION_MINOR     0
#define PRODUCT_FW_VERSION_REVISION  0
#define PRODUCT_FW_VERSION_STRING    "1.0.0"

/* ── 设备标识 ────────────────────────────────────────────────────── */
#define PRODUCT_SERIAL_NUMBER        "MGCRADAR0001"

/* ── ZCL 自定义属性 ID ──────────────────────────────────────────── */
#define PRODUCT_ZCL_ATTR_SERIAL_NUMBER_ID   0x4001

/* ── 数据结构 ────────────────────────────────────────────────────── */
typedef struct {
    uint8_t major;
    uint8_t minor;
    uint8_t revision;
    char    string[32];   /* 与 esp_app_desc_t.version 等长, 避免截断 */
} product_version_t;

typedef struct {
    char    brand_name[16];
    char    model[16];
    char    serial_number[20];
    char    product_name[48];
} product_device_id_t;

typedef struct {
    product_device_id_t device_id;
    product_version_t   hw_version;
    product_version_t   fw_version;
    uint8_t             user_data[32];
} product_info_t;

extern product_info_t g_product;

void product_init(void);

const product_info_t *product_get_info(void);

const char *product_get_manufacturer_name(void);
const char *product_get_model_identifier(void);

#ifdef __cplusplus
}
#endif
