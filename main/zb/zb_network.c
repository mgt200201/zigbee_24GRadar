/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee Network — 网络状态机
 * 进入配网后 LED 500ms 闪烁; 入网成功后关闭 LED 并同步传感器状态
 */

#include "zb/zb_network.h"
#include "zb/zb_sensor.h"
#include "hal/hal_led.h"
#include "product/product_config.h"
#include "esp_log.h"
#include "esp_zigbee_core.h"

static const char *TAG = "ZB_NWK";

static bool s_joined;
static bool s_commissioning;

static void on_commissioning_timeout(void);
static void schedule_commissioning(uint8_t mode);

bool zb_network_is_joined(void)        { return s_joined; }
bool zb_network_is_commissioning(void) { return s_commissioning; }

void zb_network_start_steering(void)
{
    s_commissioning = true;
    ESP_LOGI(TAG, "Enter commissioning, LED blink 500ms");
    hal_led_blink(PRODUCT_COMMISSION_ON_MS, PRODUCT_COMMISSION_OFF_MS);
    esp_zb_scheduler_alarm((esp_zb_callback_t)on_commissioning_timeout,
                           0, ZB_STEERING_TIMEOUT_MS);
    schedule_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
}

static void schedule_commissioning(uint8_t mode)
{
    esp_zb_scheduler_alarm((esp_zb_callback_t)esp_zb_bdb_start_top_level_commissioning,
                           mode, 100);
}

static void on_commissioning_timeout(void)
{
    if (!s_commissioning) return;
    s_commissioning = false;
    ESP_LOGI(TAG, "Commissioning timeout");
    if (s_joined) {
        hal_led_set(false);
        zb_sensor_store_to_zcl();
    } else {
        hal_led_blink_stop();
        ESP_LOGW(TAG, "Steering timeout — waiting for user action");
    }
}

static void zb_report_state_delayed(uint8_t param)
{
    (void)param;
    ESP_LOGI(TAG, "Delayed sensor sync to gateway");
    zb_sensor_store_to_zcl();
    zb_sensor_report_state();
}

void zb_network_on_boot(bool factory_new)
{
    if (factory_new) {
        ESP_LOGI(TAG, "Factory new — start auto commissioning");
        zb_network_start_steering();
    } else {
        ESP_LOGI(TAG, "Rebooted — joined saved network");
        s_joined = true;
        hal_led_set(false);
        /* 延迟到 ZBOSS 主循环上下文写属性并上报 */
        esp_zb_scheduler_alarm((esp_zb_callback_t)zb_report_state_delayed, 0, 3000);
    }
}

void zb_network_on_steering_ok(void)
{
    s_commissioning = false;
    s_joined = true;
    ESP_LOGI(TAG, "Joined network successfully");
    hal_led_set(false);
    esp_zb_scheduler_alarm((esp_zb_callback_t)zb_report_state_delayed, 0, 3000);

    esp_zb_ieee_addr_t ext_pan;
    esp_zb_get_extended_pan_id(ext_pan);
    esp_zb_ieee_addr_t long_addr;
    esp_zb_get_long_address(long_addr);
    ESP_LOGI(TAG, "PAN=0x%04x CH=%u SA=0x%04x",
             (unsigned int)esp_zb_get_pan_id(),
             (unsigned int)esp_zb_get_current_channel(),
             (unsigned int)esp_zb_get_short_address());
    /* 字节序为小端, 网关/上位机显示时通常反序 */
    ESP_LOGI(TAG, "IEEE=%02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x",
             long_addr[7], long_addr[6], long_addr[5], long_addr[4],
             long_addr[3], long_addr[2], long_addr[1], long_addr[0]);
}

void zb_network_on_steering_fail(void)
{
    ESP_LOGI(TAG, "Steering failed (commissioning=%d)", s_commissioning);
    if (s_commissioning) {
        schedule_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
    }
}

void zb_network_on_links_lost(void)
{
    if (s_joined) {
        ESP_LOGW(TAG, "Lost all links");
        s_joined = false;
        zb_network_start_steering();
    }
}

void zb_network_on_leave(void)
{
    ESP_LOGI(TAG, "Device left network");
    s_joined = false;
    zb_network_start_steering();
}

void zb_network_check_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Network check task started");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(ZB_NWK_CHECK_INTERVAL_MS));
        if (!s_joined || s_commissioning) continue;

        uint16_t sa = esp_zb_get_short_address();
        if (sa == 0xFFFE || sa == 0xFFFF) {
            ESP_LOGW(TAG, "Invalid short addr 0x%04x — parent lost", sa);
            s_joined = false;
            zb_network_start_steering();
        }
    }
}
