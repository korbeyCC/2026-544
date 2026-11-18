/**
 * @file    mid_Key.c
 * @brief   物理/矩阵按键输入插件实现 (事件路由器直调版)
 */

#include "mid_Key.h"
#include "mid_router.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static MID_KEY_HandleTypeDef s_mid_keys[MID_KEY_COUNT];
static MID_Key_ReadMaskCb_t  s_read_mask_cb = NULL;

static void MID_Key_InitSingle(MID_KEY_HandleTypeDef *handle, MID_Key_ID key_id)
{
    handle->ID               = key_id;
    handle->state            = KEY_ST_IDLE;
    handle->debounce_cnt     = 0;
    handle->press_start_tick = 0;
    handle->long_reported    = false;
    handle->press_reported   = false;
}

void MID_KEY_HardwareBinding(void)
{
    for (uint8_t i = 0; i < MID_KEY_COUNT; i++) {
        MID_Key_InitSingle(&s_mid_keys[i], (MID_Key_ID)i);
    }
}

void MID_Key_RegisterMaskReader(MID_Key_ReadMaskCb_t cb)
{
    s_read_mask_cb = cb;
}

/**
 * @brief  默认板载独立 GPIO 按键读取兜底 (未注册扩展扫描源时启用)
 */
static uint32_t MID_Key_ReadDefaultGpioMask(void)
{
    uint32_t mask = 0;
#ifdef KEY1_GPIO_Port
    if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET) mask |= (1UL << MID_KEY_ID_K1);
#endif
#ifdef KEY2_GPIO_Port
    if (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET) mask |= (1UL << MID_KEY_ID_K2);
#endif
#ifdef KEY3_GPIO_Port
    if (HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin) == GPIO_PIN_RESET) mask |= (1UL << MID_KEY_ID_K3);
#endif
#ifdef KEY4_GPIO_Port
    if (HAL_GPIO_ReadPin(KEY4_GPIO_Port, KEY4_Pin) == GPIO_PIN_RESET) mask |= (1UL << MID_KEY_ID_K4);
#endif
#ifdef KEY5_GPIO_Port
    if (HAL_GPIO_ReadPin(KEY5_GPIO_Port, KEY5_Pin) == GPIO_PIN_RESET) mask |= (1UL << MID_KEY_ID_K5);
#endif
#ifdef KEY6_GPIO_Port
    if (HAL_GPIO_ReadPin(KEY6_GPIO_Port, KEY6_Pin) == GPIO_PIN_RESET) mask |= (1UL << MID_KEY_ID_K6);
#endif
    return mask;
}

/**
 * @brief  封装按键事件并通过路由器推入 SYS_CH_A 队列通道
 */
static void MID_Key_ReportSingle(MID_Key_ID id, MID_KeyEventType evt)
{
    Sys_Event_t sys_evt;
    memset(&sys_evt, 0, sizeof(sys_evt));
    sys_evt.source         = SYS_EVT_SRC_KEY;
    sys_evt.ch_id          = SYS_CH_A;
    sys_evt.key.id         = (uint8_t)id;
    sys_evt.key.event_type = (uint8_t)evt;
    sys_evt.key.count      = 0;

    (void)Sys_Router_Dispatch(&sys_evt);
}

/**
 * @brief  单按键消抖与长短按状态机扫描
 */
static void MID_Key_ScanSingleKey(MID_KEY_HandleTypeDef *handle, bool pressed, uint32_t nowMs)
{
    switch (handle->state) {
        case KEY_ST_IDLE:
            if (pressed) {
                handle->state        = KEY_ST_DEBOUNCE;
                handle->debounce_cnt = 0;
            }
            break;

        case KEY_ST_DEBOUNCE:
            if (pressed) {
                handle->debounce_cnt++;
                if (handle->debounce_cnt >= MID_KEY_DEBOUNCE_TICKS) {
                    handle->state            = KEY_ST_PRESSED;
                    handle->press_start_tick = nowMs;
                    handle->long_reported    = false;
                    handle->press_reported   = true;
                    handle->debounce_cnt     = 0;
                    MID_Key_ReportSingle(handle->ID, MID_KEY_EVT_PRESS);
                }
            } else {
                handle->state = KEY_ST_IDLE;
            }
            break;

        case KEY_ST_PRESSED:
            if (pressed) {
                handle->debounce_cnt = 0;
                uint32_t duration = nowMs - handle->press_start_tick;
                if (duration >= (uint32_t)MID_KEY_LONG_TICKS * MID_KEY_SCAN_PERIOD_MS) {
                    handle->long_reported    = true;
                    handle->state            = KEY_ST_LONG_WAIT;
                    handle->press_start_tick = nowMs;
                    handle->debounce_cnt     = 0;
                    MID_Key_ReportSingle(handle->ID, MID_KEY_EVT_LONG);
                }
            } else {
                /* 释放滤波消抖: 连续确认后再判定短按抬起，防止触点弹跳误判 */
                handle->debounce_cnt++;
                if (handle->debounce_cnt >= MID_KEY_DEBOUNCE_TICKS) {
                    handle->state = KEY_ST_IDLE;
                    if (!handle->long_reported) {
                        MID_Key_ReportSingle(handle->ID, MID_KEY_EVT_RELEASE);
                    }
                }
            }
            break;

        case KEY_ST_LONG_WAIT:
            if (pressed) {
                handle->debounce_cnt = 0;
                uint32_t duration = nowMs - handle->press_start_tick;
                if (duration >= (uint32_t)MID_KEY_REPEAT_TICKS * MID_KEY_SCAN_PERIOD_MS) {
                    handle->press_start_tick = nowMs;
                    MID_Key_ReportSingle(handle->ID, MID_KEY_EVT_LONG_REP);
                }
            } else {
                handle->debounce_cnt++;
                if (handle->debounce_cnt >= MID_KEY_DEBOUNCE_TICKS) {
                    handle->state = KEY_ST_IDLE;
                }
            }
            break;

        default:
            handle->state = KEY_ST_IDLE;
            break;
    }
}

static void MID_Key_ScanAll(void)
{
    uint32_t nowMs    = (uint32_t)xTaskGetTickCount();
    uint32_t key_mask = (s_read_mask_cb != NULL) ? s_read_mask_cb() : MID_Key_ReadDefaultGpioMask();

    for (uint8_t i = 0; i < MID_KEY_COUNT; i++) {
        bool pressed = ((key_mask & (1UL << i)) != 0u);
        MID_Key_ScanSingleKey(&s_mid_keys[i], pressed, nowMs);
    }
}

void MID_Key_ScanTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();

    while (1) {
        MID_Key_ScanAll();
        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(MID_KEY_SCAN_PERIOD_MS));
    }
}

void APP_Key_Init(void)
{
    MID_KEY_HardwareBinding();
    xTaskCreate(MID_Key_ScanTask, "MID_KeyScan", 128, NULL, 3, NULL);
}
