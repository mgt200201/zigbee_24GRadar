/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * BH1750FVI-TR 光照传感器 HAL (I2C, 连续高分辨率模式)
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t hal_bh1750_init(void);

/* 读取光照, 单位 lux。返回 ESP_OK 时 *lux 有效。 */
esp_err_t hal_bh1750_read_lux(float *lux);

#ifdef __cplusplus
}
#endif
