/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * HLK-LD2401C-P 24GHz 雷达驱动
 *   串口 256000 8N1, 模块主动上报 + 命令配置, 实现依据
 *   《HLK-LD2401 串口通信协议 V1.00》(2024-10-17)
 *
 * 上报帧: F4 F3 F2 F1 | 帧内长度(2B LE) | 帧内数据 | F8 F7 F6 F5
 *   帧内数据[0] 数据类型 (0x01 工程模式 / 0x02 目标基本信息)
 *              [1] 0xAA
 *              [2] 目标状态 (0 无 / 1 运动 / 2 静止 / 3 运动+静止)
 *              [3..4] 运动距离 cm   [5] 运动能量
 *              [6..7] 静止距离 cm   [8] 静止能量
 *              [9..10] 探测距离 cm
 *   工程模式在 [10] 之后追加:
 *              最大运动距离门 N1 + 最大静止距离门 N2
 *              + 运动距离门 0~N1 能量 + 静止距离门 0~N2 能量
 *              + 光敏检测值 + OUT 脚输出状态
 *   末尾固定 0x55 0x00
 *
 * 命令帧: FD FC FB FA | 帧内长度(2B LE) | 命令字(2B) + 命令值 | 04 03 02 01
 * ACK 帧内命令字 = 发送命令字 + 0x0100, 首 2 字节为 ACK 状态 (0 成功 / 1 失败)
 */

#include "hal/hal_radar.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "HAL_RADAR";

/* ── 协议常量 ──────────────────────────────────────────────────── */
#define RADAR_RX_CHUNK        128
#define RADAR_PAYLOAD_MAX     48      /* 最大帧内长度 (工程模式满门约 35B) */

#define RADAR_HDR_LEN         4
#define RADAR_TAIL_LEN        4
#define RADAR_BASIC_LEN       13      /* 类型 + 0xAA + 9B 目标数据 + 0x55 + 0x00 */
#define RADAR_ENG_FIXED       6       /* N1 + N2 + 光敏 + OUT + 0x55 + 0x00 */

/* 命令字 (协议 2.2) */
#define RADAR_CMD_ENABLE_CFG      0x00FF  /* 使能配置, 任何配置前必须 */
#define RADAR_CMD_END_CFG         0x00FE  /* 结束配置, 恢复工作模式 */
#define RADAR_CMD_GATE_DELAY      0x0060  /* 最大距离门 + 无人持续时间 */
#define RADAR_CMD_ENG_ON          0x0062  /* 打开工程模式 */
#define RADAR_CMD_ENG_OFF         0x0063  /* 关闭工程模式 */
#define RADAR_CMD_SENSITIVITY     0x0064  /* 距离门灵敏度 */

#define RADAR_ACK_BASE            0x0100  /* ACK 帧内命令字 = 命令字 + 0x0100 */
#define RADAR_GATE_ALL            0xFFFF  /* 0x0064: 距离门值=0xFFFF 表示所有门统一 */

#define RADAR_CMD_BUF_MAX         32

static const uint8_t s_frame_hdr[RADAR_HDR_LEN]  = {0xF4, 0xF3, 0xF2, 0xF1};
static const uint8_t s_frame_tail[RADAR_TAIL_LEN] = {0xF8, 0xF7, 0xF6, 0xF5};

/* ── 接收状态机 ────────────────────────────────────────────────── */
static uint8_t  s_hdr_idx;
static uint8_t  s_len_idx;
static uint16_t s_len;
static uint8_t  s_payload[RADAR_PAYLOAD_MAX];
static uint16_t s_payload_idx;
static uint8_t  s_tail_idx;

/* ── 共享状态 ──────────────────────────────────────────────────── */
static portMUX_TYPE      s_lock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_rx_mutex;

static radar_report_t s_report;
static radar_config_t s_cfg;
static bool           s_cfg_dirty;

static bool     s_presence;         /* 延时后的有人状态 */
static bool     s_raw_last;         /* 上次原始状态 */
static uint32_t s_raw_since_ms;
static bool     s_online;
static uint32_t s_offline_since_ms; /* 掉线开始时间 */
static uint8_t  s_sync_attempts;    /* 当前配置已尝试下发次数 */
static uint32_t s_sync_last_ms;
static bool     s_cfg_applied;      /* 当前配置已成功下发给模块 */
static uint32_t s_diag_last_ms;

static uint32_t now_ms(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

/* ── 状态机 ────────────────────────────────────────────────────── */

static void radar_parser_reset(void)
{
    s_hdr_idx     = 0;
    s_len_idx     = 0;
    s_len         = 0;
    s_payload_idx = 0;
    s_tail_idx    = 0;
}

static void report_store(const radar_report_t *r)
{
    taskENTER_CRITICAL(&s_lock);
    s_report = *r;
    taskEXIT_CRITICAL(&s_lock);
}

static void report_bump_err(void)
{
    taskENTER_CRITICAL(&s_lock);
    s_report.frame_err++;
    taskEXIT_CRITICAL(&s_lock);
}

static void radar_handle_frame(void)
{
    const uint8_t *p = s_payload;
    uint16_t len = s_len;

    if (len < RADAR_BASIC_LEN || p[1] != 0xAA ||
        p[len - 2] != 0x55 || p[len - 1] != 0x00) {
        report_bump_err();
        return;
    }

    radar_report_t prev;
    taskENTER_CRITICAL(&s_lock);
    prev = s_report;
    taskEXIT_CRITICAL(&s_lock);

    radar_report_t r = prev;
    r.valid                 = true;
    r.target_state          = p[2];
    r.occupied              = (p[2] >= 0x01 && p[2] <= 0x03);
    r.moving_distance_cm    = (uint16_t)p[3] | ((uint16_t)p[4] << 8);
    r.moving_energy         = p[5];
    r.static_distance_cm    = (uint16_t)p[6] | ((uint16_t)p[7] << 8);
    r.static_energy         = p[8];
    r.detection_distance_cm = (uint16_t)p[9] | ((uint16_t)p[10] << 8);
    r.engineering           = false;
    r.frame_ok++;
    r.last_frame_ms         = now_ms();

    /* 工程模式帧: 在基本信息之后追加各距离门能量/光敏/OUT */
    if (p[0] == 0x01 && len >= RADAR_BASIC_LEN) {
        uint8_t n1 = p[11];
        uint8_t n2 = p[12];
        if (n1 <= RADAR_GATE_MAX && n2 <= RADAR_GATE_MAX &&
            len == (uint16_t)(RADAR_BASIC_LEN + n1 + n2 + RADAR_ENG_FIXED)) {
            uint16_t idx = RADAR_BASIC_LEN;
            for (uint8_t g = 0; g <= n1; g++) {
                r.motion_gate_energy[g] = p[idx++];
            }
            for (uint8_t g = 0; g <= n2; g++) {
                r.static_gate_energy[g] = p[idx++];
            }
            r.light_value     = p[idx++];
            r.out_state       = p[idx++];
            r.max_motion_gate = n1;
            r.max_static_gate = n2;
            r.engineering     = true;
        }
    }

    report_store(&r);

    /* 只在"有人/无人"翻转时打 INFO, 避免状态在 1/2/3 之间抖动刷屏 */
    if (!prev.valid || prev.occupied != r.occupied) {
        ESP_LOGI(TAG, "uart %s state=%u mv=%ucm/%u st=%ucm/%u det=%ucm%s",
                 r.occupied ? "occupied" : "clear",
                 r.target_state, r.moving_distance_cm, r.moving_energy,
                 r.static_distance_cm, r.static_energy, r.detection_distance_cm,
                 r.engineering ? " (eng)" : "");
    } else {
        ESP_LOGD(TAG, "state=%u mv=%ucm/%u st=%ucm/%u det=%ucm",
                 r.target_state, r.moving_distance_cm, r.moving_energy,
                 r.static_distance_cm, r.static_energy, r.detection_distance_cm);
    }
}

/* 逐字节喂入状态机: 帧头 → 长度 → 帧内数据 → 帧尾 */
static void radar_feed_byte(uint8_t b)
{
    if (s_hdr_idx < RADAR_HDR_LEN) {
        if (b == s_frame_hdr[s_hdr_idx]) {
            s_hdr_idx++;
        } else {
            s_hdr_idx = (b == s_frame_hdr[0]) ? 1 : 0;
        }
        return;
    }

    if (s_len_idx < 2) {
        if (s_len_idx == 0) {
            s_len = b;
        } else {
            s_len |= (uint16_t)b << 8;
        }
        s_len_idx++;
        if (s_len_idx == 2) {
            if (s_len < RADAR_BASIC_LEN || s_len > RADAR_PAYLOAD_MAX) {
                radar_parser_reset();
                return;
            }
            s_payload_idx = 0;
        }
        return;
    }

    if (s_payload_idx < s_len) {
        s_payload[s_payload_idx++] = b;
        return;
    }

    if (b == s_frame_tail[s_tail_idx]) {
        s_tail_idx++;
        if (s_tail_idx == RADAR_TAIL_LEN) {
            radar_handle_frame();
            radar_parser_reset();
        }
    } else {
        /* 帧尾不匹配: 丢弃当前帧并尝试重新同步 */
        radar_parser_reset();
        if (b == s_frame_hdr[0]) {
            s_hdr_idx = 1;
        }
    }
}

/* ── 命令下发 ──────────────────────────────────────────────────── */

static bool radar_send_cmd(uint16_t cmd, const uint8_t *val, size_t vlen)
{
    uint8_t buf[RADAR_CMD_BUF_MAX];
    size_t  n = 0;

    if (vlen + 12 > sizeof(buf)) {
        return false;
    }

    const uint16_t flen = (uint16_t)(2 + vlen);   /* 命令字 + 命令值 */

    buf[n++] = 0xFD; buf[n++] = 0xFC; buf[n++] = 0xFB; buf[n++] = 0xFA;
    buf[n++] = (uint8_t)(flen & 0xFF);
    buf[n++] = (uint8_t)(flen >> 8);
    buf[n++] = (uint8_t)(cmd & 0xFF);
    buf[n++] = (uint8_t)(cmd >> 8);
    if (vlen > 0 && val != NULL) {
        memcpy(&buf[n], val, vlen);
        n += vlen;
    }
    buf[n++] = 0x04; buf[n++] = 0x03; buf[n++] = 0x02; buf[n++] = 0x01;

    return uart_write_bytes(RADAR_UART_PORT, buf, n) == (int)n;
}

/* 扫描接收缓冲, 匹配 "FD FC FB FA | len | 命令字+0x0100 | ACK状态" */
static bool radar_wait_ack(uint16_t cmd)
{
    const uint16_t want = (uint16_t)(cmd + RADAR_ACK_BASE);
    uint8_t  buf[64];
    size_t   n = 0;
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(RADAR_CMD_ACK_TIMEOUT_MS);

    while (xTaskGetTickCount() < deadline) {
        int r = uart_read_bytes(RADAR_UART_PORT, buf + n, sizeof(buf) - n,
                                pdMS_TO_TICKS(20));
        if (r > 0) {
            n += (size_t)r;
            for (size_t i = 0; i + 10 <= n; i++) {
                if (buf[i] != 0xFD || buf[i + 1] != 0xFC ||
                    buf[i + 2] != 0xFB || buf[i + 3] != 0xFA) {
                    continue;
                }
                uint16_t len  = (uint16_t)buf[i + 4] | ((uint16_t)buf[i + 5] << 8);
                uint16_t word = (uint16_t)buf[i + 6] | ((uint16_t)buf[i + 7] << 8);
                if (word != want) {
                    continue;
                }
                if (i + 6 + len + RADAR_TAIL_LEN > n) {
                    continue;   /* 帧还没收全 */
                }
                uint16_t status = (uint16_t)buf[i + 8] | ((uint16_t)buf[i + 9] << 8);
                return status == 0;
            }
            if (n > sizeof(buf) - 16) {
                memmove(buf, buf + n - 16, 16);
                n = 16;
            }
        }
    }
    return false;
}

static bool radar_cmd(uint16_t cmd, const uint8_t *val, size_t vlen)
{
    if (!radar_send_cmd(cmd, val, vlen)) {
        ESP_LOGW(TAG, "cmd 0x%04X send failed", cmd);
        return false;
    }
    if (!radar_wait_ack(cmd)) {
        ESP_LOGW(TAG, "cmd 0x%04X no ACK", cmd);
        return false;
    }
    return true;
}

static void put_u32le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

/* 使能配置 → 写参数 → 结束配置 (协议 2.4.1 流程) */
bool hal_radar_sync_config(void)
{
    if (s_rx_mutex == NULL) {
        return true;
    }

    radar_config_t c;
    hal_radar_get_cfg(&c);

    /* 同一份配置最多重试 3 次 (模块开机瞬间可能还没准备好), 之后等下次变更 */
    s_sync_attempts++;
    s_sync_last_ms = now_ms();

    if (xSemaphoreTake(s_rx_mutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    bool ok = true;
    uint8_t val[24];
    size_t  n;

    /* 0x00FF 使能配置: 命令值 0x0001 */
    const uint8_t en[2] = {0x01, 0x00};
    ok &= radar_cmd(RADAR_CMD_ENABLE_CFG, en, sizeof(en));

    /* 0x0060 最大距离门 + 无人持续时间: 每项 2B 参数字 + 4B 参数值 */
    n = 0;
    val[n++] = 0x00; val[n++] = 0x00; put_u32le(&val[n], c.max_motion_gate); n += 4;
    val[n++] = 0x01; val[n++] = 0x00; put_u32le(&val[n], c.max_static_gate); n += 4;
    val[n++] = 0x02; val[n++] = 0x00; put_u32le(&val[n], c.unmanned_delay_s); n += 4;
    ok &= radar_cmd(RADAR_CMD_GATE_DELAY, val, n);

    /* 0x0064 灵敏度: 距离门值 0xFFFF = 所有距离门用同一值 */
    n = 0;
    val[n++] = 0x00; val[n++] = 0x00; put_u32le(&val[n], RADAR_GATE_ALL); n += 4;
    val[n++] = 0x01; val[n++] = 0x00; put_u32le(&val[n], c.motion_sens); n += 4;
    val[n++] = 0x02; val[n++] = 0x00; put_u32le(&val[n], c.static_sens); n += 4;
    ok &= radar_cmd(RADAR_CMD_SENSITIVITY, val, n);

    /* 工程模式 */
    ok &= radar_cmd(c.engineering ? RADAR_CMD_ENG_ON : RADAR_CMD_ENG_OFF, NULL, 0);

    /* 0x00FE 结束配置 */
    ok &= radar_cmd(RADAR_CMD_END_CFG, NULL, 0);

    xSemaphoreGive(s_rx_mutex);

    if (ok) {
        s_sync_attempts = 0;   /* 成功即重置重试预算 */
        s_cfg_applied   = true;
        ESP_LOGI(TAG, "cfg applied: gate=%u/%u unmanned=%us sens=%u/%u eng=%d",
                 c.max_motion_gate, c.max_static_gate, c.unmanned_delay_s,
                 c.motion_sens, c.static_sens, c.engineering);
    } else {
        ESP_LOGW(TAG, "cfg not fully applied (module busy or no ACK)");
    }
    return ok;
}

/* ── 配置持久化 ────────────────────────────────────────────────── */

static void cfg_default(radar_config_t *c)
{
    memset(c, 0, sizeof(*c));
    c->max_motion_gate  = RADAR_DEF_MAX_MOTION_GATE;
    c->max_static_gate  = RADAR_DEF_MAX_STATIC_GATE;
    c->unmanned_delay_s = RADAR_DEF_UNMANNED_DELAY_S;
    c->occupied_delay_s = RADAR_DEF_OCCUPIED_DELAY_S;
    c->motion_sens      = RADAR_DEF_MOTION_SENS;
    c->static_sens      = RADAR_DEF_STATIC_SENS;
    c->max_distance_cm  = RADAR_DEF_MAX_DISTANCE_CM;
    c->engineering      = RADAR_DEF_ENGINEERING;
}

static void cfg_clamp(radar_config_t *c)
{
    if (c->max_motion_gate < RADAR_GATE_MIN || c->max_motion_gate > RADAR_GATE_MAX) {
        c->max_motion_gate = RADAR_DEF_MAX_MOTION_GATE;
    }
    if (c->max_static_gate < RADAR_GATE_MIN || c->max_static_gate > RADAR_GATE_MAX) {
        c->max_static_gate = RADAR_DEF_MAX_STATIC_GATE;
    }
    if (c->motion_sens > 100) {
        c->motion_sens = 100;
    }
    if (c->static_sens > 100) {
        c->static_sens = 100;
    }
    if (c->unmanned_delay_s > RADAR_UNMANNED_DELAY_MAX_S) {
        c->unmanned_delay_s = RADAR_UNMANNED_DELAY_MAX_S;
    }
    if (c->max_distance_cm > RADAR_MAX_DISTANCE_MAX_CM) {
        c->max_distance_cm = RADAR_MAX_DISTANCE_MAX_CM;
    }
}

static void cfg_save(const radar_config_t *c)
{
    nvs_handle_t h;
    if (nvs_open(RADAR_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "nvs open failed, cfg not persisted");
        return;
    }
    nvs_set_blob(h, RADAR_NVS_KEY_CFG, c, sizeof(*c));
    nvs_set_u8(h, "cfgv", RADAR_CFG_VERSION);
    nvs_commit(h);
    nvs_close(h);
}

static void cfg_load(radar_config_t *c)
{
    cfg_default(c);

    nvs_handle_t h;
    if (nvs_open(RADAR_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;   /* 首次上电, 用默认值 */
    }

    uint8_t ver = 0;
    bool    ok  = (nvs_get_u8(h, "cfgv", &ver) == ESP_OK && ver == RADAR_CFG_VERSION);
    if (!ok) {
        nvs_close(h);
        ESP_LOGW(TAG, "cfg version mismatch (stored=%u want=%u), reset to defaults",
                 ver, RADAR_CFG_VERSION);
        cfg_save(c);
        return;
    }

    radar_config_t stored;
    size_t len = sizeof(stored);
    if (nvs_get_blob(h, RADAR_NVS_KEY_CFG, &stored, &len) == ESP_OK &&
        len == sizeof(stored)) {
        *c = stored;
    }
    nvs_close(h);
    cfg_clamp(c);
}

/* ── 对外接口 ──────────────────────────────────────────────────── */

void hal_radar_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PIN_RADAR_OUT,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,   /* 模块未输出时保持低电平 */
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);

    const uart_config_t uart_cfg = {
        .baud_rate  = RADAR_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (s_rx_mutex == NULL) {
        s_rx_mutex = xSemaphoreCreateMutex();
    }

    ESP_ERROR_CHECK(uart_driver_install(RADAR_UART_PORT, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RADAR_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(RADAR_UART_PORT, PIN_RADAR_UART_TX, PIN_RADAR_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    radar_parser_reset();
    memset(&s_report, 0, sizeof(s_report));
    cfg_load(&s_cfg);
    s_cfg_dirty   = true;    /* 上电把 NVS 配置同步给模块 */
    s_presence    = false;
    s_raw_last    = false;
    s_raw_since_ms = now_ms();

    ESP_LOGI(TAG, "init OUT=IO%d UART%d TX=IO%d RX=IO%d @%d, cfg gate=%u/%u unmanned=%us sens=%u/%u range=%ucm eng=%d",
             PIN_RADAR_OUT, RADAR_UART_PORT, PIN_RADAR_UART_TX, PIN_RADAR_UART_RX,
             RADAR_UART_BAUD, s_cfg.max_motion_gate, s_cfg.max_static_gate,
             s_cfg.unmanned_delay_s, s_cfg.motion_sens, s_cfg.static_sens,
             s_cfg.max_distance_cm, s_cfg.engineering);
}

void hal_radar_get_report(radar_report_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL(&s_lock);
    *out = s_report;
    taskEXIT_CRITICAL(&s_lock);
}

void hal_radar_get_cfg(radar_config_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL(&s_lock);
    *out = s_cfg;
    taskEXIT_CRITICAL(&s_lock);
}

esp_err_t hal_radar_set_cfg(const radar_config_t *cfg)
{
    if (cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    radar_config_t c = *cfg;
    cfg_clamp(&c);

    taskENTER_CRITICAL(&s_lock);
    s_cfg       = c;
    s_cfg_dirty = true;
    taskEXIT_CRITICAL(&s_lock);

    s_cfg_applied   = false;
    s_sync_attempts = 0;   /* 新配置给新的重试预算 */

    cfg_save(&c);
    ESP_LOGI(TAG, "cfg updated: gate=%u/%u unmanned=%us sens=%u/%u eng=%d",
             c.max_motion_gate, c.max_static_gate, c.unmanned_delay_s,
             c.motion_sens, c.static_sens, c.engineering);
    return ESP_OK;
}

void hal_radar_factory_reset(void)
{
    radar_config_t c;
    cfg_default(&c);
    hal_radar_set_cfg(&c);
    ESP_LOGI(TAG, "cfg restored to factory default");
}

static bool radar_out_level(void)
{
    int level = gpio_get_level(PIN_RADAR_OUT);
#if RADAR_OUT_ACTIVE_HIGH
    return level != 0;
#else
    return level == 0;
#endif
}

void hal_radar_process(void)
{
    uint32_t now = now_ms();

    radar_report_t rep;
    hal_radar_get_report(&rep);

    /* 配置下发: 失败重试 3 次, 之后每 30s 再试一轮 */
    if (s_cfg_dirty) {
        if (s_sync_attempts >= 3 && (now - s_sync_last_ms) >= 30000u) {
            s_sync_attempts = 0;
        }
        if (s_sync_attempts < 3 &&
            (s_sync_attempts == 0 || (now - s_sync_last_ms) >= 1000u)) {
            if (hal_radar_sync_config()) {
                s_cfg_dirty = false;
            }
        }
    }

    const bool online = rep.valid && (now - rep.last_frame_ms) < RADAR_OFFLINE_TIMEOUT_MS;

    if (online != s_online) {
        s_online = online;
        if (online) {
            ESP_LOGI(TAG, "radar online");
        } else {
            s_offline_since_ms = now;
            ESP_LOGW(TAG, "radar offline: no valid frame for >%d ms",
                     RADAR_OFFLINE_TIMEOUT_MS);
        }
    }

    /* 原始状态: 在线取帧内容; 从未收到帧时回退 OUT 电平;
     * 掉线后先冻结上次状态, 超过 RADAR_OFFLINE_CLEAR_MS 则强制判无人 */
    bool raw;
    if (online) {
        /* 探测范围: 只有范围(默认 1m)内的运动/静止目标才算有人,
         * 超出范围一律判无人; max_distance_cm = 0 表示不限制 */
        radar_config_t c;
        hal_radar_get_cfg(&c);
        if (c.max_distance_cm == 0) {
            raw = rep.occupied;
        } else {
            const bool has_mv = (rep.target_state == 1 || rep.target_state == 3);
            const bool has_st = (rep.target_state == 2 || rep.target_state == 3);
            raw = false;
            if (has_mv && rep.moving_distance_cm > 0 &&
                rep.moving_distance_cm <= c.max_distance_cm) {
                raw = true;
            } else if (has_st && rep.static_distance_cm > 0 &&
                       rep.static_distance_cm <= c.max_distance_cm) {
                raw = true;
            }
        }
    } else if (!rep.valid) {
        raw = radar_out_level();
    } else if ((now - s_offline_since_ms) >= RADAR_OFFLINE_CLEAR_MS) {
        raw = false;
    } else {
        raw = s_presence;
    }

    if (raw != s_raw_last) {
        s_raw_last     = raw;
        s_raw_since_ms = now;
    }

    /* 延时状态机: 有人延迟由本机负责, 无人延迟由模块内部"无人持续时间"负责 */
    if (raw != s_presence) {
        radar_config_t c;
        hal_radar_get_cfg(&c);
        const uint32_t need_ms = raw ? (uint32_t)c.occupied_delay_s * 1000u : 0u;
        if ((now - s_raw_since_ms) >= need_ms) {
            s_presence = raw;
            ESP_LOGI(TAG, "presence -> %s", s_presence ? "occupied" : "clear");
        }
    }

    /* 每 5s 打一次原始数据, 便于判断是模块判有人还是本机逻辑卡住 */
    if ((now - s_diag_last_ms) >= 5000u) {
        s_diag_last_ms = now;
        radar_config_t c;
        hal_radar_get_cfg(&c);
        ESP_LOGI(TAG, "diag online=%d raw=%d presence=%d state=%u mv=%ucm/%u st=%ucm/%u det=%ucm "
                      "gate=%u/%u sens=%u/%u range=%ucm unmanned=%us applied=%d",
                 online, raw, s_presence, rep.target_state,
                 rep.moving_distance_cm, rep.moving_energy,
                 rep.static_distance_cm, rep.static_energy,
                 rep.detection_distance_cm,
                 c.max_motion_gate, c.max_static_gate,
                 c.motion_sens, c.static_sens, c.max_distance_cm,
                 c.unmanned_delay_s, s_cfg_applied);
    }
}

bool hal_radar_presence(void)
{
    return s_presence;
}

void hal_radar_uart_task(void *arg)
{
    (void)arg;
    uint8_t buf[RADAR_RX_CHUNK];
    bool first_logged = false;

    for (;;) {
        if (xSemaphoreTake(s_rx_mutex, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        int n = uart_read_bytes(RADAR_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(100));

        /* 首次收到的原始字节打一次, 便于确认模块协议/波特率是否匹配 */
        if (n > 0 && !first_logged) {
            first_logged = true;
            char hex[3 * 24 + 1] = {0};
            int shown = (n > 24) ? 24 : n;
            for (int i = 0; i < shown; i++) {
                snprintf(&hex[i * 3], 4, "%02X ", buf[i]);
            }
            ESP_LOGI(TAG, "uart first %d B: %s", shown, hex);
        }

        for (int i = 0; i < n; i++) {
            radar_feed_byte(buf[i]);
        }

        xSemaphoreGive(s_rx_mutex);
    }
}
