/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee Cluster 构建 — Occupancy Sensor (0x0107)
 *   0x0400 Illuminance Measurement (光照, lux → ZCL MeasuredValue)
 *   0x0406 Occupancy Sensing       (有人/无人 + PIR 延时/阈值可写属性)
 *   0xFC11 Radar Custom            (距离/能量/灵敏度, 厂商自定义)
 *   0x0019 OTA                     (客户端升级 + server 侧只读版本属性)
 */

#include "zb/zb_cluster.h"
#include "zb/zb_ota.h"
#include "hal/hal_radar.h"
#include "product/product.h"
#include "product/product_config.h"
#include "esp_app_desc.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_zigbee_attribute.h"
#include <string.h>

static const char *TAG = "ZB_CLUSTER";

/* ZCL 属性存放的是指针, 这些值必须静态存储 */
static uint16_t s_pir_occ_to_unocc;   /* 有人→无人延时 (秒) */
static uint16_t s_pir_unocc_to_occ;   /* 无人→有人延时 (秒) */
static uint8_t  s_pir_threshold;

/* 0xFC11 雷达遥测 */
static uint8_t  s_rd_target_state;
static uint16_t s_rd_moving_distance;
static uint8_t  s_rd_moving_energy;
static uint16_t s_rd_static_distance;
static uint8_t  s_rd_static_energy;
static uint16_t s_rd_detect_distance;
static uint8_t  s_rd_light_value;
static uint8_t  s_rd_out_state;

/* 0xFC11 雷达配置 */
static uint8_t  s_rd_max_motion_gate;
static uint8_t  s_rd_max_static_gate;
static uint8_t  s_rd_motion_sens;
static uint8_t  s_rd_static_sens;
static uint16_t s_rd_max_distance;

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
     * 雷达没有独立的 ZCL 类型, 用 PIR (0x00) 让网关按"有人传感器"识别。
     * 有人/无人延时复用 ZCL 标准 PIR 属性, 网关与 APP 可直接读写:
     *   0x0010 PIROccupiedToUnoccupiedDelay → 模块内部无人持续时间
     *   0x0011 PIRUnoccupiedToOccupiedDelay → 本机有人延时
     *   0x0012 PIRUnoccupiedToOccupiedThreshold → 有人触发阈值 */
    esp_zb_occupancy_sensing_cluster_cfg_t occ_cfg = {
        .occupancy          = 0,
        .sensor_type        = 0x00,   /* PIR */
        .sensor_type_bitmap = 0x01,   /* bit0 = PIR */
    };
    esp_zb_attribute_list_t *occ = esp_zb_occupancy_sensing_cluster_create(&occ_cfg);

    radar_config_t radar_cfg;
    hal_radar_get_cfg(&radar_cfg);
    s_pir_occ_to_unocc = radar_cfg.unmanned_delay_s;
    s_pir_unocc_to_occ = radar_cfg.occupied_delay_s;
    s_pir_threshold    = 1;

    esp_zb_cluster_add_attr(occ, ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
        ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_OCC_TO_UNOCC_DELAY_ID,
        ESP_ZB_ZCL_ATTR_TYPE_U16, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &s_pir_occ_to_unocc);
    esp_zb_cluster_add_attr(occ, ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
        ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_UNOCC_TO_OCC_DELAY_ID,
        ESP_ZB_ZCL_ATTR_TYPE_U16, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &s_pir_unocc_to_occ);
    esp_zb_cluster_add_attr(occ, ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
        ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_UNOCC_TO_OCC_THRESHOLD_ID,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &s_pir_threshold);

    esp_zb_cluster_list_add_occupancy_sensing_cluster(list, occ, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* -- Radar Custom Cluster (0xFC11, Server) --
     * 标准 ZCL 没有距离/能量/灵敏度, 用厂商自定义簇承载遥测与调参。 */
    s_rd_max_motion_gate = radar_cfg.max_motion_gate;
    s_rd_max_static_gate = radar_cfg.max_static_gate;
    s_rd_motion_sens     = radar_cfg.motion_sens;
    s_rd_static_sens     = radar_cfg.static_sens;
    s_rd_max_distance    = radar_cfg.max_distance_cm;

    esp_zb_attribute_list_t *radar = esp_zb_zcl_attr_list_create(ZB_CLUSTER_ID_RADAR_CUSTOM);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_TARGET_STATE,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &s_rd_target_state);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_MOVING_DISTANCE,
        ESP_ZB_ZCL_ATTR_TYPE_U16, ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &s_rd_moving_distance);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_MOVING_ENERGY,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &s_rd_moving_energy);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_STATIC_DISTANCE,
        ESP_ZB_ZCL_ATTR_TYPE_U16, ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &s_rd_static_distance);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_STATIC_ENERGY,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &s_rd_static_energy);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_DETECT_DISTANCE,
        ESP_ZB_ZCL_ATTR_TYPE_U16, ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &s_rd_detect_distance);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_LIGHT_VALUE,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &s_rd_light_value);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_OUT_STATE,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &s_rd_out_state);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_MAX_MOTION_GATE,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &s_rd_max_motion_gate);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_MAX_STATIC_GATE,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &s_rd_max_static_gate);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_MOTION_SENS,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &s_rd_motion_sens);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_STATIC_SENS,
        ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &s_rd_static_sens);
    esp_zb_custom_cluster_add_custom_attr(radar, ZB_ATTR_RADAR_MAX_DISTANCE,
        ESP_ZB_ZCL_ATTR_TYPE_U16, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &s_rd_max_distance);
    esp_zb_cluster_list_add_custom_cluster(list, radar, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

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
        ZB_CLUSTER_ID_RADAR_CUSTOM,            /* 雷达遥测/调参 */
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
        .app_input_cluster_count  = 6,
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
        { ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
          ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_OCC_TO_UNOCC_DELAY_ID },
        { ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
          ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_UNOCC_TO_OCC_DELAY_ID },
        { ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
          ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_UNOCC_TO_OCC_THRESHOLD_ID },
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

/* ── 属性上报默认配置 ──────────────────────────────────────────── */

/* 注册本地上报信息并启动上报。网关下发 Configure Reporting 后, 栈会自动把
 * min/max/reportable_change 更新为网关指定的值并按新参数上报; 网关从未下发时
 * 使用这里的默认值。 */
static void setup_reporting(uint16_t cluster, uint16_t attr,
                            uint16_t min_s, uint16_t max_s,
                            union esp_zb_zcl_attr_var_u delta)
{
    esp_zb_zcl_reporting_info_t info = {
        .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
        .ep = ZB_ENDPOINT_MAIN,
        .cluster_id = cluster,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .attr_id = attr,
        .u.send_info.min_interval = min_s,
        .u.send_info.max_interval = max_s,
        .u.send_info.delta = delta,
        .u.send_info.def_min_interval = min_s,
        .u.send_info.def_max_interval = max_s,
        .dst.short_addr = 0x0000,          /* 协调器/网关 */
        .dst.endpoint = ZB_ENDPOINT_GW,
        .dst.profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC,
    };
    esp_zb_zcl_attr_location_info_t loc = {
        .endpoint_id = ZB_ENDPOINT_MAIN,
        .cluster_id = cluster,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC,
        .attr_id = attr,
    };

    esp_err_t err = esp_zb_zcl_update_reporting_info(&info);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "reporting info cluster(0x%x) attr(0x%x) failed: %s",
                 cluster, attr, esp_err_to_name(err));
        return;
    }
    err = esp_zb_zcl_start_attr_reporting(loc);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "start reporting cluster(0x%x) attr(0x%x) failed: %s",
                 cluster, attr, esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "reporting cluster(0x%x) attr(0x%x) default min=%us max=%us",
             cluster, attr, min_s, max_s);
}

void zb_cluster_setup_reporting(void)
{
    /* 有人/无人: 状态变化即报, 300s 兜底 */
    setup_reporting(ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
                    ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID,
                    SENSOR_OCC_REPORT_MIN_S, SENSOR_OCC_REPORT_MAX_S,
                    (union esp_zb_zcl_attr_var_u){.u8 = 1});

    /* 光照: MeasuredValue 变化 ≥ delta 才报, 300s 兜底 */
    setup_reporting(ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
                    ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID,
                    SENSOR_LUX_REPORT_MIN_S, SENSOR_LUX_REPORT_MAX_S,
                    (union esp_zb_zcl_attr_var_u){.u16 = SENSOR_LUX_REPORT_DELTA});
}
