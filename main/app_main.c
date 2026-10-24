/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * 应用主入口 — 24G 雷达 + 光照传感器
 * 仅负责按序初始化各层、注册回调、创建 FreeRTOS 任务
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_zigbee_core.h"
#include "ha/esp_zigbee_ha_standard.h"

#include "product/product.h"
#include "product/product_config.h"
#include "hal/hal_led.h"
#include "hal/hal_button.h"
#include "hal/hal_bh1750.h"
#include "hal/hal_radar.h"
#include "zb/zb_core.h"
#include "zb/zb_network.h"
#include "zb/zb_cluster.h"
#include "zb/zb_sensor.h"

static const char *TAG = "APP_MAIN";

/* ── 需在 ZBOSS 上下文中执行的操作 ─────────────────────────────── */

static void factory_reset_zb(uint8_t param)
{
    (void)param;
    esp_zb_bdb_reset_via_local_action();
    esp_zb_scheduler_alarm((esp_zb_callback_t)esp_zb_factory_reset, 0, 500);
}

static void report_sensor_zb(uint8_t param)
{
    (void)param;
    zb_sensor_store_to_zcl();
    zb_sensor_report_state();
}

static void on_button_event(hal_button_event_t event)
{
    switch (event) {
    case BTN_EVENT_LONG_PRESS:
        ESP_LOGI(TAG, "BTN: LONG PRESS (5s)");
        if (!esp_zb_bdb_is_factory_new()) {
            ESP_LOGI(TAG, "Leave configured network → factory reset");
            hal_radar_factory_reset();   /* 雷达参数存于独立 NVS, 一并复位 */
            esp_zb_scheduler_alarm((esp_zb_callback_t)factory_reset_zb, 0, 10);
        } else if (!zb_network_is_commissioning()) {
            zb_network_start_steering();
        }
        break;

    case BTN_EVENT_DOUBLE_CLICK:
        ESP_LOGI(TAG, "BTN: DOUBLE CLICK → enter commissioning");
        if (!zb_network_is_commissioning()) {
            zb_network_start_steering();
        }
        break;

    case BTN_EVENT_SINGLE_CLICK:
        ESP_LOGI(TAG, "BTN: SINGLE CLICK → report sensor state");
        esp_zb_scheduler_alarm((esp_zb_callback_t)report_sensor_zb, 0, 0);
        break;
    }
}

/* ── 主入口 ────────────────────────────────────────────────────── */

void app_main(void)
{
    ESP_LOGI(TAG, "=== XiaoNian 24G Radar Sensor Booting ===");

    /* 1. NVS */
    ESP_ERROR_CHECK(nvs_flash_init());

    /* 2. Zigbee 平台 */
    esp_zb_platform_config_t plat_cfg = {
        .radio_config = ZB_PLATFORM_RADIO_CONFIG(),
        .host_config  = ZB_PLATFORM_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&plat_cfg));

    /* 3. 产品信息 */
    product_init();

    /* 4. HAL 层 */
    hal_led_init();
    hal_button_init(on_button_event);
    hal_radar_init();
    esp_err_t lux_err = hal_bh1750_init();
    if (lux_err != ESP_OK) {
        /* 光照传感器缺失不应阻断设备启动 */
        ESP_LOGE(TAG, "BH1750 init failed: %s", esp_err_to_name(lux_err));
    }

    /* 5. 传感器状态 */
    zb_sensor_init();

    /* 6. 创建任务
     * zb_main 需承载 Zigbee 协议栈 + 应用回调(OTA 文件头解析等), Debug 构建
     * 下栈帧偏大, 因此给 6144 而不是 4096; flash 写由 zb_ota 的独立任务负责。 */
    xTaskCreate(zb_task,               "zb_main",     6144, NULL, 5, NULL);
    xTaskCreate(hal_button_task,       "button",      4096, NULL, 5, NULL);
    xTaskCreate(zb_network_check_task, "zb_nwk_chk",  4096, NULL, 4, NULL);
    xTaskCreate(zb_sensor_task,        "sensor",      4096, NULL, 4, NULL);
    xTaskCreate(hal_radar_uart_task,   "radar_uart",  3072, NULL, 3, NULL);

    ESP_LOGI(TAG, "=== Boot Complete ===");
}
