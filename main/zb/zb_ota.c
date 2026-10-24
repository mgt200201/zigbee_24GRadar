/*
 * SPDX-FileCopyrightText: 2026 Mgt
 * SPDX-License-Identifier: MIT
 *
 * Zigbee OTA Upgrade — 终端设备(ED)侧客户端实现
 *
 * 协议流程(ZCL OTA Upgrade 0x0019, 客户端):
 *   Query Next Image → 网关回复 Image Notify / Query Response
 *   → ESP_ZB_CORE_OTA_UPGRADE_VALUE_CB_ID 依次回调:
 *       START  : 校验厂商码/镜像类型/版本, 登记会话并向写 flash 的工作任务
 *                投递 BEGIN (打开/擦除非活动 OTA 分区)
 *       RECEIVE: 剥离 OTA 文件头后把应用数据块入队, 由工作任务 esp_ota_write
 *       CHECK  : 整包完成, 校验 SubElement 声明的 app 长度与已写入一致
 *       FINISH : 工作任务执行 esp_ota_end + esp_ota_set_boot_partition, 重启
 *       ABORT  : 工作任务回收句柄, 保持当前固件不变
 *
 * 注意: esp_ota_* 是 flash 操作, 绝不能在 ZBOSS 任务(action handler)里执行,
 *       否则会打乱协议栈的临界区嵌套计数并触发
 *       assert failed: vPortExitCritical (port_uxCriticalNesting[0] > 0)。
 */

#include "zb/zb_ota.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_zigbee_ota.h"
#include "zcl/esp_zigbee_zcl_ota.h"
#include "zcl/esp_zigbee_zcl_command.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "product/product.h"
#include "product/product_config.h"

static const char *TAG = "ZB_OTA";

/* ── 版本编码: major.minor.revision → uint32 (可单调比较) ─────────── */
#define ZB_OTA_VERSION(major, minor, rev) \
    (((uint32_t)(major) << 24) | ((uint32_t)(minor) << 16) | (uint32_t)(rev))

/**
 * @brief 运行中固件版本 (来自镜像内 esp_app_desc, 由 CMakeLists 的 PROJECT_VER 写入)。
 *        每个 OTA 槽位的镜像自带版本, 升级/回滚后自动正确, 无需 NVS 另存。
 */
static uint32_t zb_ota_running_version_cached(void)
{
    static uint32_t cached;
    static bool parsed;
    if (!parsed) {
        unsigned major = 0, minor = 0, rev = 0;
        const esp_app_desc_t *desc = esp_app_get_description();
        if (desc && sscanf(desc->version, "%u.%u.%u", &major, &minor, &rev) == 3) {
            cached = ZB_OTA_VERSION(major, minor, rev);
        } else {
            /* 版本字符串非法 → 视为 0, 任何镜像都可升级, 但会告警 */
            ESP_LOGE(TAG, "invalid app version string '%s'", desc ? desc->version : "(null)");
            cached = 0;
        }
        parsed = true;
    }
    return cached;
}

#define ZB_OTA_RUNNING_VERSION  (zb_ota_running_version_cached())

/* 与网关 zb_device_ota.cpp 中的 ZB_OTA_FILE_ID 保持一致 */
#define ZB_OTA_FILE_ID_MAGIC        0x0BEEF11Eu

/* 固件 OTA 查询周期 (分钟): 与网关 query_jitter 协同 */
#define ZB_OTA_QUERY_INTERVAL_MIN   60

/* 写 flash 前的单次最大允许块大小 (与 ZCL 块上限对齐) */
#define ZB_OTA_MAX_BLOCK_SIZE       256

/* 传输停滞看门狗: 超过该时长没有新的 RECEIVE 数据则中止, 避免静默卡死。
 * 实测网关可能宣告与文件不一致的 image_size(如多/少 64B), 导致 ZBOSS 收不完整。 */
#define ZB_OTA_STALL_TIMEOUT_MS     60000

/* 进度日志间隔: 每收满该字节数打一行, 便于定位传输停在哪 */
#define ZB_OTA_PROGRESS_INTERVAL    (64 * 1024)

typedef struct {
    zb_ota_state_t          state;
    const esp_partition_t  *target_part;   /**< 非活动 OTA 分区 */
    esp_ota_handle_t        ota_handle;
    uint32_t                image_size;    /**< 镜像总字节数(来自 header) */
    uint32_t                received;      /**< 已写入字节数 */
    uint16_t                manufacturer;  /**< 镜像厂商码 */
    uint16_t                image_type;    /**< 镜像类型 */
    uint32_t                image_version; /**< 镜像版本 */
    bool                    handle_valid;
    /* 最近一次 Query Next Image 响应捕获的镜像元数据(校验用)。
     * ZBOSS 的 START 事件 ota_header 字段不保证填充(实测 manufacturer=0x0000),
     * 而查询响应消息携带完整字段(esp_zb_zcl_ota_upgrade_query_image_resp_message_t)。 */
    bool                    query_valid;
    uint16_t                query_manufacturer;
    uint16_t                query_image_type;
    uint32_t                query_file_version;
    uint32_t                query_image_size;
    /* OTA 文件头剥离: ZBOSS 把整个 OTA 文件(文件头+SubElement+app)流式交给上层,
     * 需解析并跳过前 skip_len 字节后再写入分区。 */
    uint8_t                 skip_buf[256];
    uint16_t                skip_len;
    uint16_t                skip_got;
    bool                    header_ok;
    uint32_t                app_len;     /**< SubElement 声明的应用镜像长度(校验用) */
    uint32_t                progress_mark; /**< 上次进度日志的 received 位置 */
    volatile bool           stalled;     /**< 停滞看门狗置位, 下一个回调中止本次 OTA */
    bool                    finish_posted; /**< FINISH 已投递给工作任务, 避免重复 */
} zb_ota_ctx_t;

static zb_ota_ctx_t s_ota;

/* 停滞看门狗定时器(在 s_ota 之外, memset 不会丢句柄) */
static esp_timer_handle_t   s_stall_timer;
static bool                 s_stall_timer_created;

/* ── 工具函数 ──────────────────────────────────────────────────── */

/* ── 写 flash 的工作任务 ─────────────────────────────────────────
 * esp_ota_* 是 flash 操作(擦除时会 yield, 并自行开关中断/缓存)。直接在
 * ZBOSS 的 action handler 里执行会打乱协议栈自己维护的临界区嵌套计数,
 * 实测表现为升级中途崩溃:
 *   assert failed: vPortExitCritical port.c:614 (port_uxCriticalNesting[0] > 0)
 * 因此回调里只做协议解析 + 入队, 由独立任务真正写 flash。 */
typedef enum {
    OTA_MSG_BEGIN = 0,   /* 打开/擦除目标分区 */
    OTA_MSG_DATA,        /* 写入一块应用数据 */
    OTA_MSG_FINISH,      /* 校验 + 切换启动分区 + 重启 */
    OTA_MSG_ABORT,       /* 回收句柄, 保持当前固件 */
    OTA_MSG_MARK_VALID,  /* 新固件首次启动: 取消回滚标记(写 otadata) */
} ota_msg_type_t;

typedef struct {
    uint8_t  type;
    uint16_t len;
    uint32_t image_size;                        /* BEGIN 用 */
    uint8_t  data[ZB_OTA_MAX_BLOCK_SIZE];
} ota_msg_t;

#define OTA_WORKER_STACK   6144
#define OTA_WORKER_PRIO    5
#define OTA_QUEUE_DEPTH    8   /* 覆盖 esp_ota_begin 擦除分区期间的入队堆积 */

static QueueHandle_t s_ota_queue;

static void ota_worker_task(void *arg)
{
    (void)arg;
    ota_msg_t m;

    for (;;) {
        if (xQueueReceive(s_ota_queue, &m, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        switch (m.type) {
        case OTA_MSG_BEGIN: {
            /* 上一会话若残留句柄, 先回收, 避免重复打开同一分区 */
            if (s_ota.handle_valid) {
                esp_ota_abort(s_ota.ota_handle);
                s_ota.handle_valid = false;
            }
            esp_ota_handle_t h = 0;
            esp_err_t err = esp_ota_begin(s_ota.target_part, m.image_size, &h);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "OTA aborted: esp_ota_begin failed: %s", esp_err_to_name(err));
                s_ota.handle_valid = false;
                s_ota.state = ZB_OTA_STATE_ABORTED;
                break;
            }
            s_ota.ota_handle   = h;
            s_ota.handle_valid = true;
            break;
        }
        case OTA_MSG_DATA:
            if (!s_ota.handle_valid) {
                break;
            }
            if (esp_ota_write(s_ota.ota_handle, m.data, m.len) != ESP_OK) {
                ESP_LOGE(TAG, "OTA aborted: esp_ota_write failed");
                esp_ota_abort(s_ota.ota_handle);
                s_ota.handle_valid = false;
                s_ota.state = ZB_OTA_STATE_ABORTED;
            }
            break;
        case OTA_MSG_ABORT:
            if (s_ota.handle_valid) {
                esp_ota_abort(s_ota.ota_handle);
                s_ota.handle_valid = false;
            }
            break;
        case OTA_MSG_FINISH: {
            if (!s_ota.handle_valid) {
                break;
            }
            s_ota.handle_valid = false;
            /* esp_ota_end 会校验镜像的 esp_image_header 与 SHA256(若启用) */
            if (esp_ota_end(s_ota.ota_handle) != ESP_OK) {
                ESP_LOGE(TAG, "OTA aborted: image verification failed (esp_ota_end)");
                s_ota.state = ZB_OTA_STATE_ABORTED;
                break;
            }
            if (esp_ota_set_boot_partition(s_ota.target_part) != ESP_OK) {
                ESP_LOGE(TAG, "OTA aborted: set boot partition failed");
                s_ota.state = ZB_OTA_STATE_ABORTED;
                break;
            }
            ESP_LOGW(TAG, "OTA verified, rebooting into new firmware (0x%08lx)",
                     (unsigned long)s_ota.image_version);
            s_ota.state = ZB_OTA_STATE_IDLE;
            esp_restart();   /* 不返回 */
            break;
        }
        case OTA_MSG_MARK_VALID: {
            const esp_partition_t *running = esp_ota_get_running_partition();
            esp_ota_img_states_t st;
            if (esp_ota_get_state_partition(running, &st) == ESP_OK &&
                st == ESP_OTA_IMG_PENDING_VERIFY) {
                ESP_LOGI(TAG, "first boot of new firmware, marking valid");
                esp_ota_mark_app_valid_cancel_rollback();
            }
            break;
        }
        default:
            break;
        }
    }
}

static bool ota_worker_ensure(void)
{
    if (s_ota_queue) {
        return true;
    }
    s_ota_queue = xQueueCreate(OTA_QUEUE_DEPTH, sizeof(ota_msg_t));
    if (!s_ota_queue) {
        ESP_LOGE(TAG, "OTA worker queue create failed");
        return false;
    }
    if (xTaskCreate(ota_worker_task, "ota_write", OTA_WORKER_STACK, NULL,
                    OTA_WORKER_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "OTA worker task create failed");
        vQueueDelete(s_ota_queue);
        s_ota_queue = NULL;
        return false;
    }
    return true;
}

/* 入队一条消息; 正常工作流下队列不会满(网关逐块请求), 超时即视为异常 */
static bool ota_post(const ota_msg_t *m)
{
    if (!s_ota_queue) {
        return false;
    }
    return xQueueSend(s_ota_queue, m, pdMS_TO_TICKS(1000)) == pdTRUE;
}

static bool ota_post_data(const uint8_t *data, uint16_t len)
{
    ota_msg_t m = { .type = OTA_MSG_DATA, .len = len };
    if (len > sizeof(m.data)) {
        return false;
    }
    memcpy(m.data, data, len);
    return ota_post(&m);
}

static bool ota_post_simple(ota_msg_type_t type)
{
    ota_msg_t m = { .type = (uint8_t)type };
    return ota_post(&m);
}

/* 停滞看门狗回调: 只置位标记并告警, 具体中止在下一个 ZBOSS 回调里执行,
 * 避免在定时器任务上下文直接操作 esp_ota / s_ota 造成并发问题。 */
static void ota_stall_timeout_cb(void *arg)
{
    (void)arg;
    if (s_ota.state == ZB_OTA_STATE_RECEIVING || s_ota.state == ZB_OTA_STATE_APPLYING) {
        s_ota.stalled = true;
        ESP_LOGE(TAG, "OTA stall: no data for %d s (got %lu/%lu bytes), aborting next event",
                 ZB_OTA_STALL_TIMEOUT_MS / 1000,
                 (unsigned long)s_ota.received, (unsigned long)s_ota.image_size);
    }
}

/* 布防停滞看门狗(每次收到数据后调用; start_once 需先 stop, 保证可重复布防) */
static void ota_stall_arm(void)
{
    if (!s_stall_timer_created && s_stall_timer == NULL) {
        esp_timer_create_args_t args = {
            .callback = ota_stall_timeout_cb,
            .name = "zb_ota_stall",
        };
        if (esp_timer_create(&args, &s_stall_timer) != ESP_OK) {
            ESP_LOGW(TAG, "stall watchdog unavailable, continuing");
            return;
        }
        s_stall_timer_created = true;
    }
    if (s_stall_timer_created && s_stall_timer) {
        esp_timer_stop(s_stall_timer);
        esp_timer_start_once(s_stall_timer, (uint64_t)ZB_OTA_STALL_TIMEOUT_MS * 1000);
    }
}

static void ota_fail(const char *reason)
{
    ESP_LOGE(TAG, "OTA aborted: %s", reason);
    if (s_stall_timer_created && s_stall_timer) {
        esp_timer_stop(s_stall_timer);
    }
    s_ota.state = ZB_OTA_STATE_ABORTED;
    /* 交由工作任务回收已打开的 ota 句柄(flash 操作不能在 ZBOSS 任务里做) */
    ota_post_simple(OTA_MSG_ABORT);
}

/* 应用载荷已完整写入分区(权威值 = SubElement 声明的 app_len)时, 自行完成
 * 收尾并重启, 不再等待 ZBOSS 派发 CHECK/FINISH。
 * 原因: ZBOSS OTA Server 宣告的 image_size = 文件字节数 + 64B(ZBOSS 内部
 * 构造的文件头), 客户端按宣告值计数, 而传输只下发文件本身, 永远差 64B,
 * 客户端因此不会发 Upgrade End, CHECK/FINISH 永不触发, 设备卡死。
 * 实际的 esp_ota_end/切换分区由工作任务执行。 */
static void ota_complete_async(void)
{
    if (s_ota.finish_posted) {
        return;
    }
    s_ota.finish_posted = true;
    if (s_stall_timer_created && s_stall_timer) {
        esp_timer_stop(s_stall_timer);
    }
    s_ota.state = ZB_OTA_STATE_APPLYING;
    if (!ota_post_simple(OTA_MSG_FINISH)) {
        s_ota.state = ZB_OTA_STATE_ABORTED;
    }
}

/** 是否允许接受该镜像: 厂商码/镜像类型必须匹配, 版本必须高于当前 */
static bool ota_image_acceptable(uint16_t manufacturer, uint16_t image_type, uint32_t version)
{
    /* 实测网关(ZBOSS 1.6.x)的查询响应/START 事件头不携带厂商码(0x0000),
     * 无法据此区分镜像来源。此环境网关为自有设备, 以镜像类型+版本校验兜底。 */
    if (manufacturer == 0x0000) {
        ESP_LOGW(TAG, "warn: image manufacturer unspecified (0x0000), rely on type/version check");
    } else if (manufacturer != PRODUCT_ZIGBEE_MANUFACTURER_CODE) {
        ESP_LOGW(TAG, "reject: manufacturer 0x%04x != 0x%04x",
                 manufacturer, PRODUCT_ZIGBEE_MANUFACTURER_CODE);
        return false;
    }
    if (image_type != PRODUCT_OTA_IMAGE_TYPE) {
        ESP_LOGW(TAG, "reject: image_type 0x%04x != 0x%04x",
                 image_type, PRODUCT_OTA_IMAGE_TYPE);
        return false;
    }
    if (version <= ZB_OTA_RUNNING_VERSION) {
        ESP_LOGW(TAG, "reject: no upgrade (new 0x%08lx <= running 0x%08lx)",
                 (unsigned long)version, (unsigned long)ZB_OTA_RUNNING_VERSION);
        return false;
    }
    return true;
}

/* ── VALUE 回调各阶段 ──────────────────────────────────────────── */

static esp_err_t ota_on_start(const esp_zb_zcl_ota_upgrade_value_message_t *msg)
{
    if (s_ota.state == ZB_OTA_STATE_RECEIVING || s_ota.state == ZB_OTA_STATE_APPLYING) {
        ESP_LOGW(TAG, "busy: another OTA in progress");
        return ESP_ERR_INVALID_STATE;
    }

    /* ZBOSS 的 START 事件 ota_header 字段不保证填充(实测 manufacturer=0x0000),
     * 镜像元数据以 Query Next Image 响应捕获值为准, 事件头仅作回退。 */
    const uint16_t manuf = s_ota.query_valid ? s_ota.query_manufacturer : msg->ota_header.manufacturer_code;
    const uint16_t itype = s_ota.query_valid ? s_ota.query_image_type   : msg->ota_header.image_type;
    const uint32_t ver   = s_ota.query_valid ? s_ota.query_file_version : msg->ota_header.file_version;
    const uint32_t isize = s_ota.query_valid ? s_ota.query_image_size   : msg->ota_header.image_size;

    if (!ota_image_acceptable(manuf, itype, ver)) {
        return ESP_ERR_INVALID_ARG;
    }

    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (!target) {
        ota_fail("no OTA slot available (check partitions.csv)");
        return ESP_ERR_NOT_FOUND;
    }
    if (isize == 0 || isize > target->size) {
        ota_fail("image size does not fit the target slot");
        return ESP_ERR_INVALID_SIZE;
    }

    /* esp_ota_begin 会擦除目标分区; 原运行分区不受影响。
     * 擦除属于 flash 操作, 交给工作任务执行, 这里只登记会话并投递 BEGIN。 */
    if (!ota_worker_ensure()) {
        ota_fail("OTA worker unavailable");
        return ESP_ERR_NO_MEM;
    }

    /* 只清本会话的解析状态, 不 memset 整个 ctx: 工作任务可能仍在处理
     * 上一会话的 ABORT/DATA。 */
    s_ota.skip_len       = 0;
    s_ota.skip_got       = 0;
    s_ota.header_ok      = false;
    s_ota.app_len        = 0;
    s_ota.received       = 0;
    s_ota.progress_mark  = 0;
    s_ota.stalled        = false;
    s_ota.finish_posted  = false;
    s_ota.handle_valid   = false;   /* 工作任务打开分区后置位 */
    s_ota.target_part    = target;
    s_ota.image_size     = isize;
    s_ota.manufacturer   = manuf;
    s_ota.image_type     = itype;
    s_ota.image_version  = ver;
    s_ota.state          = ZB_OTA_STATE_RECEIVING;

    ota_msg_t begin = { .type = OTA_MSG_BEGIN, .image_size = isize };
    if (!ota_post(&begin)) {
        ota_fail("failed to queue OTA begin");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "OTA start: ver=0x%08lx size=%lu slot=%s",
             (unsigned long)s_ota.image_version, (unsigned long)s_ota.image_size, target->label);
    ota_stall_arm();
    return ESP_OK;
}

static esp_err_t ota_on_receive(const esp_zb_zcl_ota_upgrade_value_message_t *msg)
{
    if (s_ota.state != ZB_OTA_STATE_RECEIVING) {
        ESP_LOGW(TAG, "RECEIVE without active session");
        return ESP_ERR_INVALID_STATE;
    }
    if (s_ota.stalled) {
        ota_fail("transfer stalled (no data timeout)");
        return ESP_ERR_TIMEOUT;
    }
    if (!msg->payload || msg->payload_size == 0 || msg->payload_size > ZB_OTA_MAX_BLOCK_SIZE) {
        ota_fail("bad block payload");
        return ESP_ERR_INVALID_SIZE;
    }
    if (s_ota.received + msg->payload_size > s_ota.image_size) {
        ota_fail("block overflows declared image size");
        return ESP_ERR_INVALID_SIZE;
    }

    const uint8_t *data = msg->payload;
    size_t len = msg->payload_size;

    /* 首次接收: ZBOSS 把整个 OTA 文件(文件头+SubElement+app)流式交给上层。
     * 若直接把文件头写入分区, esp_ota_write 会报 "invalid magic byte
     * (expected 0xE9, saw 0x1e)"。需解析文件头得到 header_length, 再跳过
     * SubElement 头(2B tag + 4B len)后, 才把应用镜像写入分区。 */
    if (!s_ota.header_ok) {
        while (len > 0 && !s_ota.header_ok) {
            size_t room = sizeof(s_ota.skip_buf) - s_ota.skip_got;
            if (room == 0) {
                ota_fail("OTA file header too large");
                return ESP_ERR_INVALID_SIZE;
            }
            size_t take = (len < room) ? len : room;
            memcpy(s_ota.skip_buf + s_ota.skip_got, data, take);
            s_ota.skip_got += (uint16_t)take;
            data += take;
            len -= take;

            if (s_ota.skip_len == 0 && s_ota.skip_got >= 8) {
                uint32_t file_id;
                uint16_t hlen;
                memcpy(&file_id, s_ota.skip_buf, 4);
                /* header_length 在 offset 6; offset 4 是 header_version(0x0100=256) */
                memcpy(&hlen, s_ota.skip_buf + 6, 2);
                if (file_id != ZB_OTA_FILE_ID_MAGIC) {
                    ota_fail("bad OTA file magic");
                    return ESP_ERR_INVALID_ARG;
                }
                if (hlen < 6 || hlen > sizeof(s_ota.skip_buf)) {
                    ota_fail("bad OTA header_length");
                    return ESP_ERR_INVALID_ARG;
                }
                s_ota.skip_len = hlen;
            }
            if (s_ota.skip_len > 0 && s_ota.skip_got >= s_ota.skip_len + 6) {
                uint16_t tag;
                uint32_t sub_len;
                memcpy(&tag, s_ota.skip_buf + s_ota.skip_len, 2);
                memcpy(&sub_len, s_ota.skip_buf + s_ota.skip_len + 2, 4);
                if (tag != 0x0000) {  /* 0x0000 = Upgrade Image */
                    ota_fail("unexpected OTA subelement tag");
                    return ESP_ERR_INVALID_ARG;
                }
                s_ota.skip_len += 6;  /* 剥离总长 = 文件头 + SubElement 头 */
                s_ota.app_len = sub_len;
                s_ota.header_ok = true;
                ESP_LOGI(TAG, "stripped OTA header (%u B), subelement app len=%lu",
                         (unsigned)(s_ota.skip_len - 6), (unsigned long)sub_len);
                /* 校验: image_size(网关宣告的整包长度)应等于 文件头+SubElement+app。
                 * 不一致说明网关上镜像与内部结构对不上(实测网关多 64B),
                 * ZBOSS 会按 image_size 计数导致收不完整而卡死, 必须告警。 */
                if (s_ota.image_size != (uint32_t)s_ota.skip_len + sub_len) {
                    ESP_LOGW(TAG, "warn: image_size=%lu != header+subelement+app=%lu "
                                  "(raw stream will never match, OTA may stall)",
                             (unsigned long)s_ota.image_size,
                             (unsigned long)((uint32_t)s_ota.skip_len + sub_len));
                }
            }
        }
        if (!s_ota.header_ok) {
            ota_stall_arm();  /* 本次载荷不足以解析文件头, 等下一块 */
            return ESP_OK;
        }
        /* 首块可能把部分 app 数据一并缓冲(整块被吞入 skip_buf), 剥离文件头后
         * 缓冲里 [skip_len, skip_got) 仍是 app 内容, 必须补写, 否则分区会从
         * app 中部开始(esp_ota 报 invalid magic byte, saw 0x00)。 */
        size_t excess = s_ota.skip_got - s_ota.skip_len;
        if (excess > 0) {
            if (!ota_post_data(s_ota.skip_buf + s_ota.skip_len, (uint16_t)excess)) {
                ota_fail("OTA write queue full (header flush)");
                return ESP_ERR_NO_MEM;
            }
            s_ota.received += (uint32_t)excess;
        }
        s_ota.skip_got = 0;  /* 已补写, 防止后续块再次重复写入 */
    }

    if (len > 0) {
        if (!ota_post_data(data, (uint16_t)len)) {
            ota_fail("OTA write queue full");
            return ESP_ERR_NO_MEM;
        }
        s_ota.received += (uint32_t)len;
    }

    /* 逐包打印(调试用): 每个 RECEIVE 回调一行, 定位传输停在哪。
     * app = 剥离 skip_len(62)B 头后累计写入分区的应用字节数;
     * raw = 文件原始偏移(received+62), 与网关 next_data_cb 的 sent(read_offset) 直接对齐。 */
    if (s_ota.header_ok) {
        ESP_LOGI(TAG, "OTA RX +%u -> app %lu/%lu raw %lu",
                 (unsigned int)len, (unsigned long)s_ota.received,
                 (unsigned long)s_ota.app_len,
                 (unsigned long)(s_ota.received + s_ota.skip_len));
    }

    /* 应用载荷收满(权威值 = SubElement 声明的 app_len)。网关宣告的 image_size
     * 比文件多 64B, ZBOSS 客户端不会派发 CHECK/FINISH, 必须自行收尾。 */
    if (s_ota.header_ok && s_ota.app_len > 0 && s_ota.received >= s_ota.app_len) {
        ota_complete_async();
        return ESP_OK;
    }

    /* 进度日志: 每收满 64KB 打一行, 定位传输停在哪 */
    if (s_ota.header_ok && s_ota.app_len > 0 &&
        s_ota.received - s_ota.progress_mark >= ZB_OTA_PROGRESS_INTERVAL) {
        ESP_LOGI(TAG, "OTA progress %lu/%lu (zb task stack free min %u B)",
                 (unsigned long)s_ota.received, (unsigned long)s_ota.app_len,
                 (unsigned)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));
        s_ota.progress_mark = s_ota.received;
    }
    ota_stall_arm();  /* 有数据到达, 重置停滞看门狗 */
    return ESP_OK;
}

static esp_err_t ota_on_check(void)
{
    if (s_ota.state != ZB_OTA_STATE_RECEIVING) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_ota.stalled) {
        ota_fail("transfer stalled (no data timeout)");
        return ESP_ERR_TIMEOUT;
    }
    /* 权威期望 = SubElement 声明的 app 长度(直接来自文件)。
     * 兼容两种网关语义: image_size=整个文件 或 image_size=应用镜像。 */
    uint32_t expect = s_ota.app_len;
    if (s_ota.received != expect) {
        if (s_ota.image_size > s_ota.skip_len &&
            s_ota.received == s_ota.image_size - s_ota.skip_len) {
            ESP_LOGW(TAG, "image_size counted the whole OTA file, accepted");
        } else if (s_ota.received == s_ota.image_size) {
            ESP_LOGW(TAG, "image_size already excludes OTA header, accepted");
        } else {
            ESP_LOGE(TAG, "incomplete: got %lu / %lu",
                     (unsigned long)s_ota.received, (unsigned long)expect);
            ota_fail("image incomplete");
            return ESP_ERR_INVALID_SIZE;
        }
    }
    /* 收满了: 停止停滞看门狗, 交工作任务做 esp_ota_end + 切换分区 + 重启 */
    ota_complete_async();
    return ESP_OK;
}

static esp_err_t ota_on_finish(void)
{
    if (s_ota.state != ZB_OTA_STATE_APPLYING) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 本地已提前投递过 FINISH 时这里是幂等的 */
    ota_complete_async();
    return ESP_OK;
}

/* ── 对外接口 ──────────────────────────────────────────────────── */

esp_err_t zb_ota_add_client_cluster(esp_zb_cluster_list_t *cluster_list)
{
    ESP_RETURN_ON_FALSE(cluster_list, ESP_ERR_INVALID_ARG, TAG, "cluster_list is NULL");

    esp_zb_ota_cluster_cfg_t ota_cfg = {
        .ota_upgrade_file_version       = ZB_OTA_RUNNING_VERSION,
        .ota_upgrade_downloaded_file_ver = ZB_OTA_RUNNING_VERSION,
        .ota_upgrade_manufacturer      = PRODUCT_ZIGBEE_MANUFACTURER_CODE,
        .ota_upgrade_image_type        = PRODUCT_OTA_IMAGE_TYPE,
        .ota_min_block_reque           = ESP_ZB_OTA_UPGRADE_MIN_BLOCK_PERIOD_DEF_VALUE,
        .ota_upgrade_file_offset       = ESP_ZB_ZCL_OTA_UPGRADE_FILE_OFFSET_DEF_VALUE,
        .ota_image_upgrade_status      = ESP_ZB_ZCL_OTA_UPGRADE_IMAGE_STATUS_DEF_VALUE,
    };
    memset(ota_cfg.ota_upgrade_server_id, 0xFF, sizeof(ota_cfg.ota_upgrade_server_id));

    esp_zb_attribute_list_t *ota_attr = esp_zb_ota_cluster_create(&ota_cfg);
    ESP_RETURN_ON_FALSE(ota_attr, ESP_ERR_NO_MEM, TAG, "esp_zb_ota_cluster_create failed");

    /* OTA 客户端变量(0xfff1): ZBOSS 内部在 Image Notify / Query Next Image 等路径都会
     * 读取该属性, 缺失会导致 zcl_ota_upgrade_commands.c 断言崩溃重启。
     * 网关 OTA Server 侧同样显式注册了 0xfff0 服务器变量(见 zb_device_ota.cpp)。 */
    static esp_zb_zcl_ota_upgrade_client_variable_t client_var = {
        .timer_query   = ESP_ZB_ZCL_OTA_UPGRADE_QUERY_TIMER_COUNT_DEF,  /* 24*60 分钟 */
        .hw_version    = 0,
        .max_data_size = 223,   /* ZCL 默认最大块大小(与网关块缓冲对齐) */
    };
    ESP_RETURN_ON_ERROR(
        esp_zb_ota_cluster_add_attr(ota_attr, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_CLIENT_DATA_ID,
                                    (void *)&client_var),
        TAG, "add OTA client variable");

    /* 0xfff2 / 0xfff3: 升级服务器地址(2B 短地址)与端点(1B)。
     * ZBOSS 1.6.8 的 zb_zcl_ota_upgrade_start_client() 在收到 Image Notify 后
     * 会依次 zb_zcl_get_attr_desc_a(0x0000 / 0xfff2 / 0xfff3) 并直接写指针,
     * 任一属性缺失即 zb_assert(zcl_ota_upgrade_commands.c:371/378/383) abort。
     * 实测崩溃栈: zb_zcl_ota_upgrade_start_client -> zb_assert。
     * esp_zb_ota_cluster_create() 只创建标准属性与 0xfff1, 这两个必须手动补。 */
    static uint16_t ota_server_addr = 0x0000;   /* 协调器短地址, ZBOSS 会覆盖 */
    static uint8_t  ota_server_ep   = ZB_ENDPOINT_GW;
    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_add_attr(ota_attr, ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,
                                ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ADDR_ID,
                                ESP_ZB_ZCL_ATTR_TYPE_U16,
                                ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE,
                                (void *)&ota_server_addr),
        TAG, "add OTA server addr attr");
    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_add_attr(ota_attr, ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,
                                ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ENDPOINT_ID,
                                ESP_ZB_ZCL_ATTR_TYPE_U8,
                                ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE,
                                (void *)&ota_server_ep),
        TAG, "add OTA server endpoint attr");

    /* 客户端角色: 主动 Query Next Image 向网关索取固件 */
    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_list_add_ota_cluster(cluster_list, ota_attr, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE),
        TAG, "add OTA client cluster failed");

    /* ── OTA server 侧只读属性(供网关 Read Attributes 读版本) ──────────
     * ZCL 的 Read Attributes 由簇的 server 侧应答; 设备原来只有 client 角色,
     * 网关读 0x0019/0x0002 会拿不到。这里用 custom cluster 只登记一组只读属性,
     * 不注册 OTA server 的查询/传输行为, 因此不会影响上面的客户端升级流程。 */
    static uint32_t srv_file_version;
    static uint16_t srv_stack_version  = 0x0002;   /* Zigbee stack version */
    static uint8_t  srv_image_status   = 0x00;     /* 0 = Normal */
    static uint16_t srv_manufacturer   = PRODUCT_ZIGBEE_MANUFACTURER_CODE;
    static uint16_t srv_image_type     = PRODUCT_OTA_IMAGE_TYPE;
    srv_file_version = ZB_OTA_RUNNING_VERSION;

    esp_zb_attribute_list_t *ota_srv =
        esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE);
    ESP_RETURN_ON_FALSE(ota_srv, ESP_ERR_NO_MEM, TAG, "create OTA server attr list");

    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_add_attr(ota_srv, ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,
            ESP_ZB_ZCL_ATTR_OTA_UPGRADE_FILE_VERSION_ID, ESP_ZB_ZCL_ATTR_TYPE_U32,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &srv_file_version),
        TAG, "add CurrentFileVersion");
    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_add_attr(ota_srv, ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,
            ESP_ZB_ZCL_ATTR_OTA_UPGRADE_STACK_VERSION_ID, ESP_ZB_ZCL_ATTR_TYPE_U16,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &srv_stack_version),
        TAG, "add CurrentStackVersion");
    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_add_attr(ota_srv, ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,
            ESP_ZB_ZCL_ATTR_OTA_UPGRADE_IMAGE_STATUS_ID, ESP_ZB_ZCL_ATTR_TYPE_8BIT_ENUM,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &srv_image_status),
        TAG, "add ImageUpgradeStatus");
    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_add_attr(ota_srv, ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,
            ESP_ZB_ZCL_ATTR_OTA_UPGRADE_MANUFACTURE_ID, ESP_ZB_ZCL_ATTR_TYPE_U16,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &srv_manufacturer),
        TAG, "add ManufacturerID");
    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_add_attr(ota_srv, ESP_ZB_ZCL_CLUSTER_ID_OTA_UPGRADE,
            ESP_ZB_ZCL_ATTR_OTA_UPGRADE_IMAGE_TYPE_ID, ESP_ZB_ZCL_ATTR_TYPE_U16,
            ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY, &srv_image_type),
        TAG, "add ImageTypeID");

    ESP_RETURN_ON_ERROR(
        esp_zb_cluster_list_add_ota_cluster(cluster_list, ota_srv,
                                            ESP_ZB_ZCL_CLUSTER_SERVER_ROLE),
        TAG, "add OTA server-side version cluster failed");

    ESP_LOGI(TAG, "OTA cluster ready: client(role=client) + version attrs(role=server), "
                  "CurrentFileVersion=0x%08lx",
             (unsigned long)ZB_OTA_RUNNING_VERSION);
    return ESP_OK;
}

esp_err_t zb_ota_handle_action(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    switch (callback_id) {
    case ESP_ZB_CORE_OTA_UPGRADE_VALUE_CB_ID: {
        const esp_zb_zcl_ota_upgrade_value_message_t *msg = message;
        if (!msg) {
            return ESP_ERR_INVALID_ARG;
        }
        switch (msg->upgrade_status) {
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_START:
            return ota_on_start(msg);
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_APPLY:
            return ESP_OK;   /* 校验已在 START 完成; APPLY 仅为协议确认 */
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_RECEIVE:
            return ota_on_receive(msg);
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_CHECK:
            return ota_on_check();
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_FINISH:
            return ota_on_finish();
        case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_ABORT:
            ESP_LOGW(TAG, "OTA aborted by server");
            ota_fail("aborted by server");
            return ESP_OK;
        default:
            return ESP_OK;
        }
    }

    case ESP_ZB_CORE_OTA_UPGRADE_QUERY_IMAGE_RESP_CB_ID: {
        const esp_zb_zcl_ota_upgrade_query_image_resp_message_t *resp = message;
        if (!resp) {
            return ESP_ERR_INVALID_ARG;
        }
        if (resp->query_status != ESP_ZB_ZCL_STATUS_SUCCESS) {
            /* 无可用镜像(常规情况) 不打 ERROR 日志 */
            ESP_LOGD(TAG, "query: no image (status=0x%02x)", resp->query_status);
            s_ota.query_valid = false;
            return ESP_OK;
        }
        /* 缓存镜像元数据: ZBOSS START 事件头字段不全, START 校验以查询响应为准 */
        s_ota.query_valid        = true;
        s_ota.query_manufacturer = resp->manufacturer_code;
        s_ota.query_image_type   = resp->image_type;
        s_ota.query_file_version = resp->file_version;
        s_ota.query_image_size   = resp->image_size;
        ESP_LOGI(TAG, "query: image available ver=0x%08lx size=%lu manuf=0x%04x type=0x%04x",
                 (unsigned long)resp->file_version, (unsigned long)resp->image_size,
                 resp->manufacturer_code, resp->image_type);
        return ESP_OK;
    }

    default:
        return ESP_ERR_NOT_SUPPORTED;
    }
}

void zb_ota_mark_app_valid_on_boot(void)
{
    /* 新固件首次启动成功后调用, 取消 bootloader 的回滚待定标记。
     * 该接口会写 otadata, 同样不能在 Zigbee 任务里直接执行, 交给工作任务。 */
    if (!ota_worker_ensure()) {
        return;
    }
    ota_post_simple(OTA_MSG_MARK_VALID);
}

zb_ota_state_t zb_ota_get_state(void)
{
    return s_ota.state;
}

uint32_t zb_ota_running_version(void)
{
    return ZB_OTA_RUNNING_VERSION;
}

/* ── 客户端主动查询 (绕开 Image Notify 崩溃路径) ─────────────────── */

static void zb_ota_query_task(void *param)
{
    /* server_ep: 网关应用端点; server_addr: 0 = 协调器 */
    esp_err_t err = esp_zb_ota_upgrade_client_query_image_req(ZB_ENDPOINT_GW, 0x0000);
    ESP_LOGI(TAG, "OTA query sent to gateway (err=%s)", esp_err_to_name(err));
}

void zb_ota_query_now(void)
{
    /* ZBOSS 调用统一调度到协议栈上下文执行, 避免在回调上下文直接发送请求 */
    esp_zb_scheduler_user_alarm(zb_ota_query_task, NULL, 0);
}
