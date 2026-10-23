/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 传感器状态机实现
 *   光照: BH1750 每 2s 采样, 值变化时写 ZCL 属性, 上报节奏由栈按
 *         Configure Reporting (min/max/reportable_change) 决定
 *   有人: 雷达帧内容 100ms 轮询, 延时状态机在 hal_radar 内完成, 变化时写属性
 *   雷达遥测: 距离/能量/光敏 定时刷进自定义簇属性 (0xFC11), 由网关按需读取
 */

#include "zb/zb_sensor.h"
#include "zb/zb_network.h"
#include "hal/hal_bh1750.h"
#include "hal/hal_radar.h"
#include "product/product_config.h"
#include "esp_log.h"
#include "esp_zigbee_core.h"
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ZB_SENSOR";

static uint16_t s_lux_mv;
static bool     s_occupied;
static uint32_t s_radar_last_frame_ms;   /* 已刷入属性的雷达帧时间戳 */
static uint32_t s_radar_last_pub_ms;

/* ── 工具 ──────────────────────────────────────────────────────── */

uint16_t zb_sensor_lux_to_zcl(float lux)
{
    if (lux <= 0.0f) {
        return 0;
    }
    float mv = 10000.0f * log10f(lux) + 1.0f;
    if (mv <= 0.0f) {
        return 0;
    }
    if (mv >= 0xFFFE) {
        return 0xFFFE;
    }
    return (uint16_t)(mv + 0.5f);
}

uint16_t zb_sensor_get_lux_mv(void) { return s_lux_mv; }
bool     zb_sensor_is_occupied(void) { return s_occupied; }

static uint32_t now_ms(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static void report_attr(uint16_t cluster, uint16_t attr)
{
    esp_zb_zcl_report_attr_cmd_t rep = {
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .zcl_basic_cmd = {
            .dst_addr_u.addr_short = 0x0000,     /* 协调器/网关 */
            .dst_endpoint = ZB_ENDPOINT_GW,
            .src_endpoint = ZB_ENDPOINT_MAIN,
        },
        /* Report Attributes 是 server→client, direction 必须 TO_CLI */
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI,
        .dis_default_resp = 1,
        .clusterID   = cluster,
        .attributeID = attr,
    };
    esp_err_t err = esp_zb_zcl_report_attr_cmd_req(&rep);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "report cluster(0x%x) attr(0x%x) failed: %s",
                 cluster, attr, esp_err_to_name(err));
    }
}

/* ── 雷达遥测 → 自定义簇属性 (0xFC11) ──────────────────────────── */

static void set_radar_u8(uint16_t attr, uint8_t v)
{
    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN, ZB_CLUSTER_ID_RADAR_CUSTOM,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr, &v, false);
}

static void set_radar_u16(uint16_t attr, uint16_t v)
{
    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN, ZB_CLUSTER_ID_RADAR_CUSTOM,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr, &v, false);
}

void zb_sensor_store_radar_to_zcl(void)
{
    radar_report_t r;
    hal_radar_get_report(&r);

    set_radar_u8(ZB_ATTR_RADAR_TARGET_STATE,     r.target_state);
    set_radar_u16(ZB_ATTR_RADAR_MOVING_DISTANCE, r.moving_distance_cm);
    set_radar_u8(ZB_ATTR_RADAR_MOVING_ENERGY,    r.moving_energy);
    set_radar_u16(ZB_ATTR_RADAR_STATIC_DISTANCE, r.static_distance_cm);
    set_radar_u8(ZB_ATTR_RADAR_STATIC_ENERGY,    r.static_energy);
    set_radar_u16(ZB_ATTR_RADAR_DETECT_DISTANCE, r.detection_distance_cm);
    set_radar_u8(ZB_ATTR_RADAR_LIGHT_VALUE,      r.light_value);
    set_radar_u8(ZB_ATTR_RADAR_OUT_STATE,        r.out_state);

    s_radar_last_frame_ms = r.last_frame_ms;
    s_radar_last_pub_ms   = now_ms();
    ESP_LOGD(TAG, "radar telemetry: state=%u mv=%ucm st=%ucm det=%ucm",
             r.target_state, r.moving_distance_cm, r.static_distance_cm,
             r.detection_distance_cm);
}

/* ── ZCL 写入 ──────────────────────────────────────────────────── */

void zb_sensor_store_to_zcl(void)
{
    uint16_t lux = s_lux_mv;
    uint8_t  occ = s_occupied ? 1 : 0;

    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
        ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID, &lux, false);
    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
        ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID, &occ, false);

    zb_sensor_store_radar_to_zcl();

    ESP_LOGI(TAG, "ZCL store: lux_mv=%u occupied=%u", lux, occ);
}

void zb_sensor_report_state(void)
{
    if (!zb_network_is_joined()) {
        ESP_LOGW(TAG, "Skip sensor report — not joined");
        return;
    }
    report_attr(ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
                ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID);
    report_attr(ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
                ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID);
    ESP_LOGI(TAG, "Reported lux_mv=%u occupied=%u", s_lux_mv, s_occupied ? 1 : 0);
}

/* ── 上报调度 (ZBOSS 上下文) ─────────────────────────────────────
 * 实测栈内 reporting 不按 Configure Reporting 发送(日志里 stack report 从未发生),
 * 因此由应用层读网关下发到栈里的 min/max/delta, 主动发送 Report Attributes:
 *   - 值变化且 |diff| >= delta, 且距上次上报 >= min_interval
 *   - 距上次上报 >= max_interval 强制上报; max=0xFFFF 表示网关关闭该属性上报
 * 属性写入用 check=false: 跳过"属性是否可写"校验, 否则 Illuminance/Occupancy
 * 这类 READ|REPORTING 属性会被整次丢弃, 上报出去一直是旧值。 */

#define REPORT_TICK_MS      1000
#define REPORT_MAX_DISABLED 0xFFFF

static uint16_t s_lux_written = 0xFFFF;
static uint8_t  s_occ_written = 0xFF;

static bool     s_occ_valid;          /* 是否已上报过, 用于组网后首帧基线 */
static bool     s_lux_valid;
static uint8_t  s_occ_last;
static uint16_t s_lux_last;
static uint32_t s_occ_sent_ms;
static uint32_t s_lux_sent_ms;

static uint16_t s_cfg_omin, s_cfg_omax, s_cfg_lmin, s_cfg_lmax, s_cfg_ldelta;

static esp_zb_zcl_reporting_info_t *reporting_info(uint16_t cluster, uint16_t attr)
{
    esp_zb_zcl_attr_location_info_t loc = {
        .endpoint_id  = ZB_ENDPOINT_MAIN,
        .cluster_id   = cluster,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .manuf_code   = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC,
        .attr_id      = attr,
    };
    return esp_zb_zcl_find_reporting_info(loc);
}

/* 读回属性存储区, 用来确认写入是否真的生效 */
static uint8_t attr_stored_u8(uint16_t cluster, uint16_t attr)
{
    esp_zb_zcl_attr_t *a = esp_zb_zcl_get_attribute(ZB_ENDPOINT_MAIN, cluster,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr);
    return (a && a->data_p) ? *(uint8_t *)a->data_p : 0xFF;
}

static uint16_t attr_stored_u16(uint16_t cluster, uint16_t attr)
{
    esp_zb_zcl_attr_t *a = esp_zb_zcl_get_attribute(ZB_ENDPOINT_MAIN, cluster,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr);
    return (a && a->data_p) ? *(uint16_t *)a->data_p : 0xFFFF;
}

/* 属性值同步 (ZBOSS 上下文) */
static void attr_sync_cb(uint8_t param)
{
    (void)param;

    uint16_t lux = s_lux_mv;
    uint8_t  occ = s_occupied ? 1 : 0;

    if (lux != s_lux_written) {
        esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
            ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
            ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID, &lux, false);
        s_lux_written = lux;
    }
    if (occ != s_occ_written) {
        esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
            ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
            ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID, &occ, false);
        s_occ_written = occ;
    }
}

static void report_tick_cb(uint8_t param)
{
    (void)param;

    if (zb_network_is_joined()) {
        attr_sync_cb(0);

        esp_zb_zcl_reporting_info_t *oi = reporting_info(
            ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
            ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID);
        esp_zb_zcl_reporting_info_t *li = reporting_info(
            ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
            ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID);

        uint16_t omin = oi ? oi->u.send_info.min_interval : SENSOR_OCC_REPORT_MIN_S;
        uint16_t omax = oi ? oi->u.send_info.max_interval : SENSOR_OCC_REPORT_MAX_S;
        uint16_t lmin = li ? li->u.send_info.min_interval : SENSOR_LUX_REPORT_MIN_S;
        uint16_t lmax = li ? li->u.send_info.max_interval : SENSOR_LUX_REPORT_MAX_S;
        uint16_t ldelta = li ? li->u.send_info.delta.u16 : SENSOR_LUX_REPORT_DELTA;

        if (omin != s_cfg_omin || omax != s_cfg_omax || lmin != s_cfg_lmin ||
            lmax != s_cfg_lmax || ldelta != s_cfg_ldelta) {
            s_cfg_omin = omin; s_cfg_omax = omax;
            s_cfg_lmin = lmin; s_cfg_lmax = lmax; s_cfg_ldelta = ldelta;
            ESP_LOGI(TAG, "report cfg: occ min=%us max=%us | lux min=%us max=%us delta=%u",
                     omin, omax, lmin, lmax, ldelta);
        }

        uint32_t now = now_ms();
        uint8_t  occ = s_occupied ? 1 : 0;

        /* 有人/无人: 布尔量, 变化即报 */
        if (omax != REPORT_MAX_DISABLED) {
            bool first   = !s_occ_valid;
            bool changed = first || (occ != s_occ_last);
            bool min_ok  = first || (omin == 0) ||
                           ((now - s_occ_sent_ms) >= (uint32_t)omin * 1000u);
            bool max_due = !first && (omax != 0) &&
                           ((now - s_occ_sent_ms) >= (uint32_t)omax * 1000u);

            if ((changed && min_ok) || max_due) {
                report_attr(ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
                            ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID);
                s_occ_valid   = true;
                s_occ_last    = occ;
                s_occ_sent_ms = now;
                ESP_LOGI(TAG, "report occupied=%u (attr=%u)", occ,
                         attr_stored_u8(ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
                                        ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID));
            }
        }

        /* 光照强度: delta=0 表示任何变化都报 */
        if (lmax != REPORT_MAX_DISABLED) {
            int32_t diff = (int32_t)s_lux_mv - (int32_t)s_lux_last;
            uint32_t adiff = (diff < 0) ? (uint32_t)(-diff) : (uint32_t)diff;

            bool first   = !s_lux_valid;
            bool changed = first || (ldelta == 0 ? (s_lux_mv != s_lux_last)
                                                 : (adiff >= ldelta));
            bool min_ok  = first || (lmin == 0) ||
                           ((now - s_lux_sent_ms) >= (uint32_t)lmin * 1000u);
            bool max_due = !first && (lmax != 0) &&
                           ((now - s_lux_sent_ms) >= (uint32_t)lmax * 1000u);

            if ((changed && min_ok) || max_due) {
                report_attr(ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
                            ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID);
                s_lux_valid   = true;
                s_lux_last    = s_lux_mv;
                s_lux_sent_ms = now;
                ESP_LOGI(TAG, "report lux=%u (attr=%u)", s_lux_mv,
                         attr_stored_u16(ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
                                         ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID));
            }
        }
    }

    esp_zb_scheduler_alarm((esp_zb_callback_t)report_tick_cb, 0, REPORT_TICK_MS);
}

static void radar_telemetry_cb(uint8_t param)
{
    (void)param;
    zb_sensor_store_radar_to_zcl();
}

/* ── 初始化 / 采样任务 ─────────────────────────────────────────── */

void zb_sensor_init(void)
{
    s_lux_mv = 0;
    s_occupied = false;
    s_radar_last_frame_ms = 0;
    s_radar_last_pub_ms = 0;
}

void zb_sensor_task(void *arg)
{
    (void)arg;

    uint32_t last_lux_ms = 0;
    bool     tick_armed  = false;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(SENSOR_PRESENCE_POLL_MS));
        uint32_t now = now_ms();

        /* 组网后启动上报调度 */
        if (!tick_armed && zb_network_is_joined()) {
            tick_armed = true;
            s_cfg_omin = s_cfg_omax = s_cfg_lmin = s_cfg_lmax = s_cfg_ldelta = 0;
            s_occ_valid = false;
            s_lux_valid = false;
            esp_zb_scheduler_alarm((esp_zb_callback_t)report_tick_cb, 0, REPORT_TICK_MS);
        }

        /* 有人状态: 驱动内部完成掉线判定与延时, 这里只做边沿更新 */
        hal_radar_process();
        bool occupied = hal_radar_presence();
        if (occupied != s_occupied) {
            s_occupied = occupied;
            ESP_LOGI(TAG, "presence → %s", s_occupied ? "occupied" : "clear");
            esp_zb_scheduler_alarm((esp_zb_callback_t)attr_sync_cb, 0, 0);
        }

        /* 雷达遥测: 有新帧且超过最小刷新间隔时刷进自定义簇属性 */
        radar_report_t rep;
        hal_radar_get_report(&rep);
        if (rep.last_frame_ms != s_radar_last_frame_ms &&
            (now - s_radar_last_pub_ms) >= SENSOR_TELEMETRY_MIN_MS) {
            esp_zb_scheduler_alarm((esp_zb_callback_t)radar_telemetry_cb, 0, 0);
        }

        /* 光照: 定期采样; 值变化时立即同步到 ZCL, 上报节奏由栈按网关卡尺决定 */
        if ((now - last_lux_ms) >= SENSOR_LUX_SAMPLE_MS) {
            last_lux_ms = now;
            float lux;
            if (hal_bh1750_read_lux(&lux) == ESP_OK) {
                uint16_t mv = zb_sensor_lux_to_zcl(lux);
                ESP_LOGI(TAG, "lux=%.1f mv=%u", lux, mv);
                if (mv != s_lux_mv) {
                    s_lux_mv = mv;
                    esp_zb_scheduler_alarm((esp_zb_callback_t)attr_sync_cb, 0, 0);
                }
            } else {
                ESP_LOGW(TAG, "BH1750 read failed");
            }
        }
    }
}
