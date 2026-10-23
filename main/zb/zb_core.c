/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee Core — ZBOSS 栈 init / device register / signal handler / main loop
 * 信号处理器将具体逻辑委托给 zb_network 模块
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_zigbee_core.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "zcl_utility.h"
#include <string.h>

#include "zb/zb_core.h"
#include "zb/zb_network.h"
#include "zb/zb_cluster.h"
#include "zb/zb_sensor.h"
#include "zb/zb_ota.h"
#include "hal/hal_radar.h"
#include "product/product.h"
#include "product/product_config.h"

static const char *TAG = "ZB_CORE";

#if !defined ZB_ED_ROLE
#error Define ZB_ED_ROLE in menuconfig to compile Zigbee ED source.
#endif

/* ── 属性写入回调 ───────────────────────────────────────────────── */

static esp_err_t zb_attribute_handler(const esp_zb_zcl_set_attr_value_message_t *message)
{
    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty message");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS,
                        ESP_ERR_INVALID_ARG, TAG, "Received message: error status(%d)",
                        message->info.status);

    ESP_LOGI(TAG, "Received: endpoint(%d) cluster(0x%x) attribute(0x%x) size(%d)",
             message->info.dst_endpoint, message->info.cluster,
             message->attribute.id, message->attribute.data.size);

    if (message->info.dst_endpoint != ZB_ENDPOINT_MAIN) {
        return ESP_OK;
    }

    uint8_t *val = (uint8_t *)message->attribute.data.value;

    /* 网关写 Basic 0x1FFF=129: 请求设备主动上报传感器状态 + 查询 OTA */
    if (message->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_BASIC &&
        message->attribute.id == ZB_ATTR_STATUS_QUERY_TRIGGER &&
        val && *val == ZB_STATUS_QUERY_VALID_CMD) {
        ESP_LOGI(TAG, "Gateway requested state report (0x1FFF=%d)", *val);
        zb_sensor_store_to_zcl();
        zb_sensor_report_state();
        zb_ota_query_now();
        return ESP_OK;
    }

    /* 雷达参数写入: 0x0406 PIR 延时 / 0xFC11 自定义簇 距离门与灵敏度
     * 校验与 NVS 落盘在 hal_radar_set_cfg() 内完成, 实际下发给雷达模块
     * 由 sensor 任务在非 ZBOSS 上下文中异步执行。 */
    if (val == NULL) {
        return ESP_OK;
    }

    radar_config_t cfg;
    hal_radar_get_cfg(&cfg);
    const uint16_t size = message->attribute.data.size;
    bool cfg_changed = false;

    if (message->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING) {
        uint16_t v = 0;
        switch (message->attribute.id) {
        case ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_OCC_TO_UNOCC_DELAY_ID:
            if (size >= sizeof(v)) {
                memcpy(&v, val, sizeof(v));
                cfg.unmanned_delay_s = v;
                cfg_changed = true;
            }
            break;
        case ESP_ZB_ZCL_ATTR_OCCUPANCY_SENSING_PIR_UNOCC_TO_OCC_DELAY_ID:
            if (size >= sizeof(v)) {
                memcpy(&v, val, sizeof(v));
                cfg.occupied_delay_s = v;
                cfg_changed = true;
            }
            break;
        default:
            break;
        }
    } else if (message->info.cluster == ZB_CLUSTER_ID_RADAR_CUSTOM && size >= 1) {
        switch (message->attribute.id) {
        case ZB_ATTR_RADAR_MAX_MOTION_GATE: cfg.max_motion_gate = val[0]; cfg_changed = true; break;
        case ZB_ATTR_RADAR_MAX_STATIC_GATE: cfg.max_static_gate = val[0]; cfg_changed = true; break;
        case ZB_ATTR_RADAR_MOTION_SENS:     cfg.motion_sens     = val[0]; cfg_changed = true; break;
        case ZB_ATTR_RADAR_STATIC_SENS:     cfg.static_sens     = val[0]; cfg_changed = true; break;
        case ZB_ATTR_RADAR_MAX_DISTANCE:
            if (size >= sizeof(uint16_t)) {
                uint16_t d = 0;
                memcpy(&d, val, sizeof(d));
                cfg.max_distance_cm = d;
                cfg_changed = true;
            }
            break;
        default: break;
        }
    }

    if (cfg_changed) {
        ESP_LOGI(TAG, "Radar cfg write: cluster(0x%x) attr(0x%x)",
                 message->info.cluster, message->attribute.id);
        hal_radar_set_cfg(&cfg);
    }
    return ESP_OK;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    switch (callback_id) {
    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID:
        return zb_attribute_handler((esp_zb_zcl_set_attr_value_message_t *)message);
    case ESP_ZB_CORE_OTA_UPGRADE_VALUE_CB_ID:
    case ESP_ZB_CORE_OTA_UPGRADE_QUERY_IMAGE_RESP_CB_ID:
        return zb_ota_handle_action(callback_id, message);
    default:
        ESP_LOGD(TAG, "Receive Zigbee action(0x%x) callback", callback_id);
        return ESP_OK;
    }
}

/* ── 信号处理入口 ──────────────────────────────────────────────── */

void esp_zb_app_signal_handler(esp_zb_app_signal_t *sg)
{
    uint32_t sig = *sg->p_app_signal;
    esp_err_t status = sg->esp_err_status;

    switch (sig) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "ZBOSS skip startup → BDB init");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;

    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        ESP_LOGI(TAG, "BDB signal: %s status=%s",
                 esp_zb_zdo_signal_to_string(sig), esp_err_to_name(status));
        if (status == ESP_OK) {
            zb_ota_mark_app_valid_on_boot();
            zb_network_on_boot(esp_zb_bdb_is_factory_new());
        } else {
            ESP_LOGW(TAG, "BDB boot failed: %s", esp_err_to_name(status));
        }
        break;

    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (status == ESP_OK) {
            zb_network_on_steering_ok();
        } else {
            zb_network_on_steering_fail();
        }
        break;

    case ESP_ZB_NWK_SIGNAL_NO_ACTIVE_LINKS_LEFT:
        ESP_LOGW(TAG, "No active links left");
        zb_network_on_links_lost();
        break;

    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        ESP_LOGW(TAG, "Device left network (kicked)");
        zb_network_on_leave();
        break;

    default:
        ESP_LOGI(TAG, "Signal: %s (0x%lx) status=%s",
                 esp_zb_zdo_signal_to_string(sig), (unsigned long)sig,
                 esp_err_to_name(status));
        break;
    }
}

/* ── ZBOSS 任务入口 ────────────────────────────────────────────── */

void zb_task(void *arg)
{
    (void)arg;

    esp_zb_cfg_t cfg = ZB_ED_CONFIG();
    esp_zb_io_buffer_size_set(256);
    esp_zb_init(&cfg);

    esp_zb_cluster_list_t *clusters = zb_cluster_build();
    esp_zb_ep_list_t *ep = zb_cluster_register_endpoint(clusters);

    esp_zb_device_register(ep);
    zb_cluster_enable_attr_reporting();
    zb_cluster_setup_reporting();
    esp_zb_core_action_handler_register(zb_action_handler);
    esp_zb_set_primary_network_channel_set(ZB_PRIMARY_CHANNEL_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}
