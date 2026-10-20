/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee Cluster 构建 — Occupancy Sensor (0x0107)
 *   0x0400 Illuminance Measurement (光照, lux → ZCL MeasuredValue)
 *   0x0406 Occupancy Sensing       (有人/无人)
 *   0x0019 OTA                     (客户端升级 + server 侧只读版本属性)
 */

#include "zb/zb_cluster.h"
#include "zb/zb_ota.h"
#include "product/product.h"
#include "product/product_config.h"
#include "esp_app_desc.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_zigbee_attribute.h"
#include <string.h>

static const char *TAG = "ZB_CLUSTER";

/* ── CHAR_STRING 转换 ──────────────────────────────────────────── */
/* 多个属性共用同一个字符串缓冲区会被后一次调用覆盖, 这里用轮转池 */
static uint8_t *make_char_string(const char *str)
{
    static uint8_t pool[8][33];
    static uint8_t idx;

    uint8_t *buf = pool[idx++ % 8];
    size_t len = strlen(str);
    if (len > 32) {
        len = 32;
    }
    buf[0] = (uint8_t)len;
    memcpy(buf + 1, str, len);
    return buf;
}

/* ── Cluster 构建 ──────────────────────────────────────────────── */

esp_zb_cluster_list_t *zb_cluster_build(void)
{
    esp_zb_cluster_list_t *list = esp_zb_zcl_cluster_list_create();

    /* -- Basic Cluster (Server) -- */
    esp_zb_attribute_list_t *basic = esp_zb_basic_cluster_create(NULL);
    esp_zb_basic_cluster_add_attr(basic,
        ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID,
        make_char_string(product_get_manufacturer_name()));
    esp_zb_basic_cluster_add_attr(basic,
        ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID,
        make_char_string(product_get_model_identifier()));
    esp_zb_basic_cluster_add_attr(basic,
        ESP_ZB_ZCL_ATTR_BASIC_SW_BUILD_ID,
        make_char_string(esp_app_get_description()->version));
    esp_zb_cluster_add_attr(basic,
        ESP_ZB_ZCL_CLUSTER_ID_BASIC,
        PRODUCT_ZCL_ATTR_SERIAL_NUMBER_ID,
        ESP_ZB_ZCL_ATTR_TYPE_CHAR_STRING,
        ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY,
        make_char_string(PRODUCT_SERIAL_NUMBER));

    /* 0x1FFF: 网关写 129 时触发设备上报当前状态 */
    static uint8_t report_trigger = 0;
    esp_zb_cluster_add_attr(basic,
        ESP_ZB_ZCL_CLUSTER_ID_BASIC,
        ZB_ATTR_STATUS_QUERY_TRIGGER,
        ESP_ZB_ZCL_ATTR_TYPE_U8,
        ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE,
        &report_trigger);

    esp_zb_cluster_list_add_basic_cluster(list, basic, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* -- Identify Cluster (Server + Client) -- */
    esp_zb_identify_cluster_cfg_t id_cfg = {
        .identify_time = ESP_ZB_ZCL_IDENTIFY_IDENTIFY_TIME_DEFAULT_VALUE,
    };
    esp_zb_attribute_list_t *id_srv = esp_zb_identify_cluster_create(&id_cfg);
    esp_zb_cluster_list_add_identify_cluster(list, id_srv, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    esp_zb_attribute_list_t *id_cli = esp_zb_identify_cluster_create(&id_cfg);
    esp_zb_cluster_list_add_identify_cluster(list, id_cli, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);

    /* -- Illuminance Measurement Cluster (Server) -- */
    esp_zb_illuminance_meas_cluster_cfg_t lux_cfg = {
        .measured_value = 0,
        .min_value      = 1,
        .max_value      = 0xFFFE,
    };
    esp_zb_attribute_list_t *lux = esp_zb_illuminance_meas_cluster_create(&lux_cfg);
    esp_zb_cluster_list_add_illuminance_meas_cluster(list, lux, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* -- Occupancy Sensing Cluster (Server) --
     * 雷达没有独立的 ZCL 类型, 用 PIR (0x00) 让网关按"有人传感器"识别。 */
    esp_zb_occupancy_sensing_cluster_cfg_t occ_cfg = {
        .occupancy          = 0,
        .sensor_type        = 0x00,   /* PIR */
        .sensor_type_bitmap = 0x01,   /* bit0 = PIR */
    };
    esp_zb_attribute_list_t *occ = esp_zb_occupancy_sensing_cluster_create(&occ_cfg);
    esp_zb_cluster_list_add_occupancy_sensing_cluster(list, occ, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* -- OTA Cluster: 客户端升级 + server 侧只读版本属性 -- */
    ESP_ERROR_CHECK(zb_ota_add_client_cluster(list));

    ESP_LOGI(TAG, "Cluster list built");
    return list;
}

/* ── Endpoint 注册 ─────────────────────────────────────────────── */

esp_zb_ep_list_t *zb_cluster_register_endpoint(esp_zb_cluster_list_t *cluster_list)
{
    static uint16_t all_clusters[] = {
        /* Input clusters (server role) */
        ESP_ZB_ZCL_CLUSTER_ID_BASIC,
        ESP_ZB_ZCL_CLUSTER_ID_IDENTIFY,
        ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
        ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
        ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,     /* server 侧只读版本属性 */
        /* Output clusters (client role) */
        ESP_ZB_ZCL_CLUSTER_ID_IDENTIFY,
        ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,     /* OTA 客户端 */
    };

    static esp_zb_af_simple_desc_1_1_t simple_desc = {
        .endpoint = ZB_ENDPOINT_MAIN,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id  = 0x0107,   /* HA Occupancy Sensor */
        .app_device_version = 0,
        .app_input_cluster_count  = 5,
        .app_output_cluster_count = 2,
        .app_cluster_list = all_clusters,
    };

    esp_zb_endpoint_config_t ep_cfg = {
        .endpoint = ZB_ENDPOINT_MAIN,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id  = 0x0107,
    };

    esp_zb_ep_list_t *ep = esp_zb_ep_list_create();
    esp_zb_ep_list_add_ep(ep, cluster_list, ep_cfg);
    ep->endpoint.simple_desc = &simple_desc;

    ESP_LOGI(TAG, "Endpoint %d registered", ZB_ENDPOINT_MAIN);
    return ep;
}

/* ── 触发 Identify ─────────────────────────────────────────────── */

void zb_identify_trigger(uint16_t seconds)
{
    ESP_LOGI(TAG, "Identify trigger (%us)", seconds);

    uint16_t id_time = seconds;
    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
        ESP_ZB_ZCL_CLUSTER_ID_IDENTIFY, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_IDENTIFY_IDENTIFY_TIME_ID, &id_time, false);

    esp_zb_zcl_identify_cmd_t cmd = {
        .zcl_basic_cmd.src_endpoint = ZB_ENDPOINT_MAIN,
        .zcl_basic_cmd.dst_endpoint = ZB_ENDPOINT_GW,
        .zcl_basic_cmd.dst_addr_u.addr_short = 0x0000,
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .identify_time = seconds,
    };
    esp_zb_zcl_identify_cmd_req(&cmd);
}

/* ── 属性访问位 ────────────────────────────────────────────────── */

/* Illuminance / Occupancy 的属性在库里是只读的; 我们既要内部写入恢复值,
 * 又要允许上报, 因此补 WRITE(0x02) + REPORTING(0x04)。 */
void zb_cluster_enable_attr_reporting(void)
{
    static const struct { uint16_t cluster; uint16_t attr; } items[] = {
        { ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
          ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID },
        { ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
          ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID },
    };

    for (uint32_t i = 0; i < sizeof(items) / sizeof(items[0]); i++) {
        esp_zb_zcl_attr_t *attr = esp_zb_zcl_get_attribute(
            ZB_ENDPOINT_MAIN, items[i].cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, items[i].attr);
        if (!attr) {
            ESP_LOGW(TAG, "attr not found cluster(0x%x) attr(0x%x)",
                     items[i].cluster, items[i].attr);
            continue;
        }
        attr->access |= ESP_ZB_ZCL_ATTR_ACCESS_REPORTING | ESP_ZB_ZCL_ATTR_ACCESS_WRITE_ONLY;
        ESP_LOGI(TAG, "enable write+report cluster(0x%x) attr(0x%x) access=0x%x",
                 items[i].cluster, items[i].attr, attr->access);
    }
}
