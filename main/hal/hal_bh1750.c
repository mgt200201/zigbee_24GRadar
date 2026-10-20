/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * BH1750FVI-TR 驱动 — I2C 连续高分辨率模式 (1 lx 分辨率, 约 120ms 转换)
 *
 * 使用新版 i2c_master 驱动: 事务与总线恢复均带超时, 传感器掉线/总线被拉死
 * 时只返回错误, 不会像旧版 driver/i2c.h 那样在 clear_bus 中死循环。
 */

#include "hal/hal_bh1750.h"
#include "product/product_config.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "HAL_BH1750";

#define BH1750_CMD_POWER_ON      0x01
#define BH1750_CMD_CONT_H_RES    0x10

#define BH1750_XFER_TIMEOUT_MS   100
#define BH1750_SCL_WAIT_US       5000

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static bool s_ready;
static esp_err_t s_init_err = ESP_OK;

static esp_err_t bh1750_write_cmd(uint8_t cmd)
{
    return i2c_master_transmit(s_dev, &cmd, 1, BH1750_XFER_TIMEOUT_MS);
}

/* 上电自检: 总线空闲时 SDA/SCL 应被外部 4.7k 上拉到高电平。
 * 任一为低 → 器件未供电 / DVI(R3+C5) 未拉高 / 焊接或走线问题。 */
static void bh1750_check_bus_idle(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_I2C_SDA) | (1ULL << PIN_I2C_SCL),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    esp_rom_delay_us(200);

    int sda = gpio_get_level(PIN_I2C_SDA);
    int scl = gpio_get_level(PIN_I2C_SCL);

    ESP_LOGI(TAG, "bus idle: SDA(IO%d)=%d SCL(IO%d)=%d", PIN_I2C_SDA, sda, PIN_I2C_SCL, scl);
    if (!sda || !scl) {
        ESP_LOGE(TAG, "SCL/SDA 未释放 (SDA=%d SCL=%d)，检查 BH1750 供电、DVI(10k 上拉) 与焊接",
                 sda, scl);
    }
}

esp_err_t hal_bh1750_init(void)
{
    bh1750_check_bus_idle();

    i2c_master_bus_config_t bus_conf = {
        .i2c_port          = BH1750_I2C_PORT,
        .sda_io_num        = PIN_I2C_SDA,
        .scl_io_num        = PIN_I2C_SCL,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_conf, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        s_init_err = err;
        return err;
    }

    /* 先复位一次总线, 清掉上一次运行/复位残留的半截传输状态 */
    err = i2c_master_bus_reset(s_bus);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "i2c_master_bus_reset failed: %s", esp_err_to_name(err));
    }

    err = i2c_master_probe(s_bus, BH1750_I2C_ADDR, BH1750_XFER_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "probe 0x%02X no ack: %s (检查 VCC/DVI/GND 焊接与 IO%d/IO%d 走线)",
                 BH1750_I2C_ADDR, esp_err_to_name(err), PIN_I2C_SDA, PIN_I2C_SCL);
        s_init_err = err;
        return err;
    }
    ESP_LOGI(TAG, "probe 0x%02X ack ok", BH1750_I2C_ADDR);

    i2c_device_config_t dev_conf = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = BH1750_I2C_ADDR,
        .scl_speed_hz    = BH1750_I2C_FREQ_HZ,
        .scl_wait_us     = BH1750_SCL_WAIT_US,
    };

    err = i2c_master_bus_add_device(s_bus, &dev_conf, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add device failed: %s", esp_err_to_name(err));
        i2c_del_master_bus(s_bus);
        s_bus = NULL;
        s_init_err = err;
        return err;
    }

    err = bh1750_write_cmd(BH1750_CMD_POWER_ON);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "power on failed: %s", esp_err_to_name(err));
        s_init_err = err;
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    err = bh1750_write_cmd(BH1750_CMD_CONT_H_RES);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set continuous H-res failed: %s", esp_err_to_name(err));
        s_init_err = err;
        return err;
    }
    /* 首次转换需要约 120~180ms, 上电先等一次 */
    vTaskDelay(pdMS_TO_TICKS(180));

    s_ready = true;
    ESP_LOGI(TAG, "init SCL=IO%d SDA=IO%d addr=0x%02X",
             PIN_I2C_SCL, PIN_I2C_SDA, BH1750_I2C_ADDR);

    /* 立即读一次, 确认链路和转换都正常 */
    float lux = 0.0f;
    err = hal_bh1750_read_lux(&lux);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "first lux = %.1f", lux);
    } else {
        ESP_LOGE(TAG, "first read failed: %s", esp_err_to_name(err));
    }
    return ESP_OK;
}

esp_err_t hal_bh1750_read_lux(float *lux)
{
    if (lux == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_ready) {
        static bool s_reason_logged;
        if (!s_reason_logged) {
            s_reason_logged = true;
            ESP_LOGW(TAG, "sensor not ready, init err: %s", esp_err_to_name(s_init_err));
        }
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t buf[2] = {0};
    esp_err_t err = i2c_master_receive(s_dev, buf, sizeof(buf), BH1750_XFER_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    uint16_t raw = ((uint16_t)buf[0] << 8) | buf[1];
    *lux = (float)raw / 1.2f;
    return ESP_OK;
}
