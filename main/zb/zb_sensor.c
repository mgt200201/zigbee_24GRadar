/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 传感器状态机实现
 *   光照: BH1750 每 2s 采样, ZCL MeasuredValue 变化超过阈值才上报 (带最小间隔)
 *   有人: 雷达 OUT 电平 100ms 轮询 + 300ms 去抖, 边沿变化立即上报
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
static uint16_t s_last_reported_mv;
static bool     s_occupied;
static uint32_t s_last_lux_report_ms;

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

/* ── ZCL 写入 ──────────────────────────────────────────────────── */

void zb_sensor_store_to_zcl(void)
{
    uint16_t lux = s_lux_mv;
    uint8_t  occ = s_occupied ? 1 : 0;

    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
        ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID, &lux, true);
    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
        ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID, &occ, true);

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
    s_last_reported_mv = s_lux_mv;
    s_last_lux_report_ms = now_ms();
    ESP_LOGI(TAG, "Reported lux_mv=%u occupied=%u", s_lux_mv, s_occupied ? 1 : 0);
}

/* ── 变化上报 (ZBOSS 上下文) ───────────────────────────────────── */

static void lux_report_cb(uint8_t param)
{
    (void)param;
    uint16_t lux = s_lux_mv;
    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
        ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID, &lux, true);
    report_attr(ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
                ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID);
    s_last_reported_mv = lux;
    s_last_lux_report_ms = now_ms();
    ESP_LOGI(TAG, "Reported lux_mv=%u", lux);
}

static void occupancy_report_cb(uint8_t param)
{
    (void)param;
    uint8_t occ = s_occupied ? 1 : 0;
    esp_zb_zcl_set_attribute_val(ZB_ENDPOINT_MAIN,
        ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID, &occ, true);
    report_attr(ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
                ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID);
    ESP_LOGI(TAG, "Reported occupied=%u", occ);
}

/* ── 初始化 / 采样任务 ─────────────────────────────────────────── */

void zb_sensor_init(void)
{
    s_lux_mv = 0;
    s_last_reported_mv = 0;
    s_occupied = false;
    s_last_lux_report_ms = 0;
}

void zb_sensor_task(void *arg)
{
    (void)arg;

    bool     raw_presence = false;
    uint32_t raw_since = now_ms();
    uint32_t last_lux_ms = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(SENSOR_PRESENCE_POLL_MS));
        uint32_t now = now_ms();

        /* 有人状态: 电平稳定超过去抖时间才认为变化 */
        bool raw = hal_radar_presence();
        if (raw != raw_presence) {
            raw_presence = raw;
            raw_since = now;
        } else if ((now - raw_since) >= SENSOR_PRESENCE_DEBOUNCE_MS &&
                   raw != s_occupied) {
            s_occupied = raw;
            ESP_LOGI(TAG, "presence → %s", s_occupied ? "occupied" : "clear");
            esp_zb_scheduler_alarm((esp_zb_callback_t)occupancy_report_cb, 0, 0);
        }

        /* 光照: 定期采样, 变化超过阈值且满足最小间隔才上报 */
        if ((now - last_lux_ms) >= SENSOR_LUX_SAMPLE_MS) {
            last_lux_ms = now;
            float lux;
            if (hal_bh1750_read_lux(&lux) == ESP_OK) {
                uint16_t mv = zb_sensor_lux_to_zcl(lux);
                int delta = (int)mv - (int)s_last_reported_mv;
                if (delta < 0) delta = -delta;
                s_lux_mv = mv;

                bool due = (delta >= SENSOR_LUX_REPORT_DELTA) ||
                           ((now - s_last_lux_report_ms) >= SENSOR_LUX_REPORT_MAX_MS);
                if (due && (now - s_last_lux_report_ms) >= SENSOR_LUX_REPORT_MIN_MS) {
                    esp_zb_scheduler_alarm((esp_zb_callback_t)lux_report_cb, 0, 0);
                }
                ESP_LOGI(TAG, "lux=%.1f mv=%u", lux, mv);
            } else {
                ESP_LOGW(TAG, "BH1750 read failed");
            }
        }
    }
}
