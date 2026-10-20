/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 产品信息实现
 */

#include "product/product.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "PRODUCT";

product_info_t g_product;

static const char s_manufacturer_name[] = PRODUCT_BRAND_NAME;
static const char s_model_identifier[]  = PRODUCT_MODEL_NAME;

/* ── 内部辅助 ──────────────────────────────────────────────────── */

static void version_fill(product_version_t *ver,
                         uint8_t major, uint8_t minor, uint8_t revision)
{
    ver->major = major;
    ver->minor = minor;
    ver->revision = revision;
    snprintf(ver->string, sizeof(ver->string), "%d.%d.%d", major, minor, revision);
}

static void device_id_fill(product_device_id_t *id)
{
    memset(id, 0, sizeof(*id));
    strncpy(id->brand_name,   PRODUCT_BRAND_NAME, sizeof(id->brand_name) - 1);
    strncpy(id->model,        PRODUCT_MODEL_NAME, sizeof(id->model) - 1);
    strncpy(id->product_name, PRODUCT_FULL_NAME,  sizeof(id->product_name) - 1);

    const char *sn = PRODUCT_SERIAL_NUMBER;
    size_t len = strlen(sn);
    if (len > sizeof(id->serial_number) - 1) {
        len = sizeof(id->serial_number) - 1;
    }
    id->serial_number[0] = (uint8_t)len;
    memcpy(&id->serial_number[1], sn, len);
}

/* ── API ───────────────────────────────────────────────────────── */

void product_init(void)
{
    memset(&g_product, 0, sizeof(g_product));

    device_id_fill(&g_product.device_id);

    version_fill(&g_product.hw_version,
                 PRODUCT_HW_VERSION_MAJOR,
                 PRODUCT_HW_VERSION_MINOR,
                 PRODUCT_HW_VERSION_REVISION);

    /* FW 版本以镜像内 esp_app_desc 为准 (由 CMakeLists 的 PROJECT_VER 写入),
     * 与 Basic SW_BUILD_ID、OTA 比较使用同一来源。 */
    snprintf(g_product.fw_version.string, sizeof(g_product.fw_version.string),
             "%s", esp_app_get_description()->version);

    ESP_LOGI(TAG, "================== Product Info ==================");
    ESP_LOGI(TAG, "  Brand : %s", g_product.device_id.brand_name);
    ESP_LOGI(TAG, "  Model : %s", g_product.device_id.model);
    ESP_LOGI(TAG, "  HW Ver: %s", g_product.hw_version.string);
    ESP_LOGI(TAG, "  FW Ver: %s", g_product.fw_version.string);
    ESP_LOGI(TAG, "===================================================");
}

const product_info_t *product_get_info(void)
{
    return &g_product;
}

const char *product_get_manufacturer_name(void)
{
    return s_manufacturer_name;
}

const char *product_get_model_identifier(void)
{
    return s_model_identifier;
}