/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee OTA Upgrade — 终端设备(ED)侧客户端
 *
 * 设计要点:
 *   1. 镜像写入非活动 OTA 分区(ota_0/ota_1), 不影响当前运行固件。
 *   2. 仅在 FINISH 且校验通过后切换启动分区并重启; 失败则 esp_ota_abort, 原固件保持不变。
 *   3. 拒绝: 厂商码/镜像类型不匹配、版本降级、电量不足、正在忙。
 *   4. 依赖 CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE 实现掉电/新固件启动失败回滚。
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_zigbee_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ZB_OTA_STATE_IDLE = 0,       /**< 空闲, 可接受新镜像 */
    ZB_OTA_STATE_RECEIVING,      /**< 正在接收数据块 */
    ZB_OTA_STATE_APPLYING,       /**< 接收完成, 等待/执行切换 */
    ZB_OTA_STATE_ABORTED,        /**< 失败/中止, 已清理 */
} zb_ota_state_t;

/**
 * @brief 在 esp_zb_init 之后、esp_zb_device_register 之前调用。
 *        向 endpoint 集群列表追加 OTA Upgrade 客户端集群(0x0019)。
 */
esp_err_t zb_ota_add_client_cluster(esp_zb_cluster_list_t *cluster_list);

/**
 * @brief 处理 OTA 相关的 Zigbee 动作回调。
 *        需在 zb_action_handler 中转发 OTA 相关的 callback_id。
 * @return ESP_OK 已处理; ESP_ERR_NOT_SUPPORTED 不是 OTA 事件。
 */
esp_err_t zb_ota_handle_action(esp_zb_core_action_callback_id_t callback_id, const void *message);

/**
 * @brief 启动时调用: 若上次新固件已通过 pending-verify 检查, 标记为有效; 否则回滚由 bootloader 处理。
 */
void zb_ota_mark_app_valid_on_boot(void);

/** @brief 当前 OTA 状态 (用于日志/诊断) */
zb_ota_state_t zb_ota_get_state(void);

/** @brief 当前运行的固件版本 (来自 product 配置) */
uint32_t zb_ota_running_version(void);

/**
 * @brief 立即向网关查询一次 OTA 镜像 (客户端主动驱动)。
 *
 *        用于绕开 Image Notify 崩溃路径: ZBOSS 1.6.4 客户端收到网关 Image Notify
 *        会在 zcl_ota_upgrade_commands.c:94 断言重启, 因此改为网关写 Basic 0x1FFF=129
 *        触发本函数, 由设备主动 Query Next Image 拉取暂存在网关的镜像。
 */
void zb_ota_query_now(void);

#ifdef __cplusplus
}
#endif
