/**
 * @file    mid_router.c
 * @brief   三载体通道化事件路由器中间件 (xQueue + Mailbox + xTaskNotify) 源文件
 */

#include "mid_router.h"
#include <stddef.h>
#include <string.h>

#if SYS_ROUTER_USE_FREERTOS
#include "task.h"

/**
 * @brief  判断当前是否处于中断上下文
 */
static bool Router_IsInISR(void)
{
    return (xPortIsInsideInterrupt() != pdFALSE);
}

/**
 * @brief  判断 FreeRTOS 调度器是否已启动运行
 */
static bool Router_IsSchedulerRunning(void)
{
    return (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
}
#endif

/* =============================================================================
 * 静态私有变量与路由通道分配表
 * ============================================================================= */

/**
 * @brief 单通道控制块 (支持 QUEUE / MAILBOX / NOTIFY 三种交付载体)
 * @details
 *  1. SYS_CH_TYPE_QUEUE   : 使用 FreeRTOS queue_handle 执行标准 FIFO 队列收发；
 *  2. SYS_CH_TYPE_MAILBOX : 使用单槽 slot，并利用 slot.type 的低 4 位记录是否已消费；
 *  3. SYS_CH_TYPE_NOTIFY  : 1A+1B 融合模式：
 *     - [1A] 通过 FreeRTOS xTaskNotify (eSetBits) 将事件独立位原子或入 task_handle 的 32 位通知字；
 *     - [1B] 通过单槽 slot 保存最新完整 Sys_Event_t，拉取时将 32 位通知位图填入 notify_mask。
 */
typedef struct {
    uint8_t       type;          /**< 通道类型: SYS_CH_TYPE_NONE / QUEUE / MAILBOX / NOTIFY */
#if SYS_ROUTER_USE_FREERTOS
    QueueHandle_t queue_handle;  /**< QUEUE 模式: FreeRTOS 队列句柄 */
    TaskHandle_t  task_handle;   /**< NOTIFY 模式: FreeRTOS 目标任务句柄 */
#endif
    Sys_Event_t   slot;          /**< MAILBOX 与 NOTIFY 模式的单槽事件缓存 */
} Sys_Channel_t;

/* 路由通道分配表与当前已注册通道计数 */
static Sys_Channel_t s_channels[SYS_CH_COUNT];
static uint8_t       s_registered_count = 0;

/* =============================================================================
 * 1. 通道初始化与专用注册 API 实现
 * ============================================================================= */

void Sys_Router_Init(void)
{
    memset(s_channels, 0, sizeof(s_channels));
    s_registered_count = 0;
}

bool Sys_Router_RegisterQueue(uint8_t ch_id, uint8_t depth)
{
    if (ch_id >= SYS_CH_COUNT || depth == 0) {
        return false;
    }

#if SYS_ROUTER_USE_FREERTOS
    Sys_Channel_t *p_ch = &s_channels[ch_id];
    if (p_ch->queue_handle == NULL) {
        p_ch->queue_handle = xQueueCreate(depth, sizeof(Sys_Event_t));
        if (p_ch->queue_handle == NULL) {
            return false;
        }
    } else {
        (void)xQueueReset(p_ch->queue_handle);
    }

    if (p_ch->type == SYS_CH_TYPE_NONE) {
        s_registered_count++;
    }
    p_ch->type = SYS_CH_TYPE_QUEUE;
    return true;
#else
    (void)ch_id;
    (void)depth;
    return false;
#endif
}

bool Sys_Router_RegisterMailbox(uint8_t ch_id)
{
    if (ch_id >= SYS_CH_COUNT) {
        return false;
    }

    Sys_Channel_t *p_ch = &s_channels[ch_id];
    if (p_ch->type == SYS_CH_TYPE_NONE) {
        s_registered_count++;
    }

    memset(&p_ch->slot, 0, sizeof(p_ch->slot));
    p_ch->type      = SYS_CH_TYPE_MAILBOX;
    p_ch->slot.type = (uint8_t)(SYS_CH_TYPE_MAILBOX | SYS_MAILBOX_CONSUMED);
    return true;
}

#if SYS_ROUTER_USE_FREERTOS
bool Sys_Router_RegisterNotify(uint8_t ch_id, TaskHandle_t task_handle)
{
    if (ch_id >= SYS_CH_COUNT || task_handle == NULL) {
        return false;
    }

    Sys_Channel_t *p_ch = &s_channels[ch_id];
    if (p_ch->type == SYS_CH_TYPE_NONE) {
        s_registered_count++;
    }

    memset(&p_ch->slot, 0, sizeof(p_ch->slot));
    p_ch->task_handle = task_handle;
    p_ch->type        = SYS_CH_TYPE_NOTIFY;
    p_ch->slot.type   = SYS_CH_TYPE_NOTIFY;
    return true;
}
#endif

uint8_t Sys_Router_GetRegisteredCount(void)
{
    return s_registered_count;
}

uint8_t Sys_Router_GetChannelType(uint8_t ch_id)
{
    if (ch_id >= SYS_CH_COUNT) {
        return SYS_CH_TYPE_NONE;
    }
    return s_channels[ch_id].type;
}

/* =============================================================================
 * 2. 事件发布 (Dispatch) 与拉取 (Poll) 核心实现
 * ============================================================================= */

Event_Result_t Sys_Router_Dispatch(const Sys_Event_t *p_evt)
{
    if (p_evt == NULL || p_evt->ch_id >= SYS_CH_COUNT) {
        return EVENT_PASS_THROUGH;
    }

    Sys_Channel_t *p_ch = &s_channels[p_evt->ch_id];
    uint8_t ch_type     = p_ch->type;
    if (ch_type == SYS_CH_TYPE_NONE) {
        return EVENT_PASS_THROUGH;
    }

    Sys_Event_t routed = *p_evt;

    /* ---------------- 载体 1: FreeRTOS xQueue 队列通道 ---------------- */
    if (ch_type == SYS_CH_TYPE_QUEUE) {
#if SYS_ROUTER_USE_FREERTOS
        if (p_ch->queue_handle == NULL) {
            return EVENT_PASS_THROUGH;
        }
        routed.type = SYS_CH_TYPE_QUEUE;
        BaseType_t ok;
        if (Router_IsInISR()) {
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            ok = xQueueSendFromISR(p_ch->queue_handle, &routed, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        } else {
            ok = xQueueSend(p_ch->queue_handle, &routed, 0);
        }
        return (ok == pdPASS) ? EVENT_ROUTED : EVENT_PASS_THROUGH;
#else
        return EVENT_PASS_THROUGH;
#endif
    }

    /* ---------------- 载体 2: 单槽覆盖邮箱通道 ---------------- */
    if (ch_type == SYS_CH_TYPE_MAILBOX) {
        routed.type = (uint8_t)(SYS_CH_TYPE_MAILBOX | SYS_MAILBOX_UNCONSUMED);
#if SYS_ROUTER_USE_FREERTOS
        bool entered_critical = (!Router_IsInISR() && Router_IsSchedulerRunning());
        if (entered_critical) {
            taskENTER_CRITICAL();
        }
#endif
        p_ch->slot = routed;
#if SYS_ROUTER_USE_FREERTOS
        if (entered_critical) {
            taskEXIT_CRITICAL();
        }
#endif
        return EVENT_ROUTED;
    }

    /* ---------------- 载体 3: FreeRTOS xTaskNotify 任务通知通道 (1A+1B) ---------------- */
    if (ch_type == SYS_CH_TYPE_NOTIFY) {
#if SYS_ROUTER_USE_FREERTOS
        if (p_ch->task_handle == NULL) {
            return EVENT_PASS_THROUGH;
        }
        routed.type = SYS_CH_TYPE_NOTIFY;
        uint32_t notify_bit = SYS_NOTIFY_BIT(routed.source, routed.raw.id, routed.raw.event_type);

        /* [1B] 保存最新完整事件结构体到单槽缓存 */
        bool entered_critical = (!Router_IsInISR() && Router_IsSchedulerRunning());
        if (entered_critical) {
            taskENTER_CRITICAL();
        }
        p_ch->slot = routed;
        if (entered_critical) {
            taskEXIT_CRITICAL();
        }

        /* [1A] 通过 eSetBits 将事件位原子或入目标任务 32 位通知字，绝不覆盖并发故障 */
        if (Router_IsInISR()) {
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            (void)xTaskNotifyFromISR(p_ch->task_handle, notify_bit, eSetBits, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        } else {
            (void)xTaskNotify(p_ch->task_handle, notify_bit, eSetBits);
        }
        return EVENT_ROUTED;
#else
        return EVENT_PASS_THROUGH;
#endif
    }

    return EVENT_PASS_THROUGH;
}

bool Sys_Router_Poll(uint8_t ch_id, Sys_Event_t *p_evt)
{
    if (ch_id >= SYS_CH_COUNT || p_evt == NULL) {
        return false;
    }

    Sys_Channel_t *p_ch = &s_channels[ch_id];
    uint8_t ch_type     = p_ch->type;
    if (ch_type == SYS_CH_TYPE_NONE) {
        return false;
    }

    /* ---------------- 载体 1: FreeRTOS xQueue 队列通道 ---------------- */
    if (ch_type == SYS_CH_TYPE_QUEUE) {
#if SYS_ROUTER_USE_FREERTOS
        if (p_ch->queue_handle == NULL) {
            return false;
        }
        return (xQueueReceive(p_ch->queue_handle, p_evt, 0) == pdPASS);
#else
        return false;
#endif
    }

    /* ---------------- 载体 2: 单槽覆盖邮箱通道 ---------------- */
    if (ch_type == SYS_CH_TYPE_MAILBOX) {
        bool has_evt = false;
#if SYS_ROUTER_USE_FREERTOS
        bool entered_critical = Router_IsSchedulerRunning();
        if (entered_critical) {
            taskENTER_CRITICAL();
        }
#endif
        if (SYS_CH_IS_UNCONSUMED(p_ch->slot.type)) {
            *p_evt          = p_ch->slot;
            p_ch->slot.type = (uint8_t)(SYS_CH_TYPE_MAILBOX | SYS_MAILBOX_CONSUMED);
            has_evt         = true;
        }
#if SYS_ROUTER_USE_FREERTOS
        if (entered_critical) {
            taskEXIT_CRITICAL();
        }
#endif
        return has_evt;
    }

    /* ---------------- 载体 3: FreeRTOS xTaskNotify 任务通知通道 (1A+1B) ---------------- */
    if (ch_type == SYS_CH_TYPE_NOTIFY) {
#if SYS_ROUTER_USE_FREERTOS
        uint32_t notify_mask = 0;
        if (xTaskNotifyWait(0, 0xFFFFFFFFUL, &notify_mask, 0) == pdTRUE && notify_mask != 0) {
            bool entered_critical = Router_IsSchedulerRunning();
            if (entered_critical) {
                taskENTER_CRITICAL();
            }
            /* [1B] 还原最新完整事件结构体 */
            *p_evt = p_ch->slot;
            if (entered_critical) {
                taskEXIT_CRITICAL();
            }
            /* [1A] 将原子读取的 32 位并发通知位图写入 Byte 4..7 (fault.notify_mask / signal.notify_mask) */
            p_evt->raw.param = notify_mask;
            return true;
        }
        return false;
#else
        return false;
#endif
    }

    return false;
}

void Sys_Router_Flush(uint8_t ch_id)
{
    if (ch_id >= SYS_CH_COUNT) {
        return;
    }

    Sys_Channel_t *p_ch = &s_channels[ch_id];
    uint8_t ch_type     = p_ch->type;

    if (ch_type == SYS_CH_TYPE_QUEUE) {
#if SYS_ROUTER_USE_FREERTOS
        if (p_ch->queue_handle != NULL) {
            (void)xQueueReset(p_ch->queue_handle);
        }
#endif
    } else if (ch_type == SYS_CH_TYPE_MAILBOX) {
#if SYS_ROUTER_USE_FREERTOS
        bool entered_critical = Router_IsSchedulerRunning();
        if (entered_critical) {
            taskENTER_CRITICAL();
        }
#endif
        p_ch->slot.type = (uint8_t)(SYS_CH_TYPE_MAILBOX | SYS_MAILBOX_CONSUMED);
#if SYS_ROUTER_USE_FREERTOS
        if (entered_critical) {
            taskEXIT_CRITICAL();
        }
#endif
    } else if (ch_type == SYS_CH_TYPE_NOTIFY) {
#if SYS_ROUTER_USE_FREERTOS
        if (p_ch->task_handle != NULL) {
            (void)xTaskNotifyStateClear(p_ch->task_handle);
            (void)ulTaskNotifyValueClear(p_ch->task_handle, 0xFFFFFFFFUL);
        }
#endif
    }
}
