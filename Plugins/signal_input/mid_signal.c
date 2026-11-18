/**
 * @file    mid_signal.c
 * @brief   开关量/光耦隔离信号输入插件实现 (通用模板)
 */

#include "mid_signal.h"
#include "mid_router.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static MID_SIGNAL_HandleTypeDef mid_signals[SIGNAL_COUNT];

static void MID_Signal_InitState(MID_SIGNAL_HandleTypeDef *sig, MID_Signal_ID id)
{
    sig->ID                = id;
    sig->state             = SIGNAL_ST_IDLE;
    sig->debounce_cnt      = 0;
    sig->active_start_tick = 0;
    sig->active_high       = false; /* 默认光耦下拉低电平有效 */
    sig->long_reported     = false;
    sig->active_reported   = false;
}

void MID_SIGNAL_HardwareBinding(void)
{
    for (uint8_t i = 0; i < SIGNAL_COUNT; i++) {
        MID_Signal_InitState(&mid_signals[i], (MID_Signal_ID)i);
    }
}

void MID_Signal_SetActiveHigh(MID_Signal_ID id, bool active_high)
{
    if (id < SIGNAL_COUNT) {
        mid_signals[id].active_high = active_high;
    }
}

/**
 * @brief  读取物理引脚原始电平是否与设定的有效极性一致
 * @note   请在 CubeMX 中按需命名 User Label (如 SIG_SAFETY_ERR / SIG_EXT_START 等)
 */
bool MID_Signal_ReadPhysActive(MID_Signal_ID id)
{
    GPIO_PinState active_level;

    if (id >= SIGNAL_COUNT) {
        return false;
    }
    active_level = mid_signals[id].active_high ? GPIO_PIN_SET : GPIO_PIN_RESET;

    switch (id) {
#ifdef SIG_SAFETY_ERR_GPIO_Port
        case SIGNAL_ID_SAFETY_ERR:
            return (HAL_GPIO_ReadPin(SIG_SAFETY_ERR_GPIO_Port, SIG_SAFETY_ERR_Pin) == active_level);
#endif
#ifdef SIG_EXT_START_GPIO_Port
        case SIGNAL_ID_EXT_START:
            return (HAL_GPIO_ReadPin(SIG_EXT_START_GPIO_Port, SIG_EXT_START_Pin) == active_level);
#endif
#ifdef SIG_EXT_STOP_GPIO_Port
        case SIGNAL_ID_EXT_STOP:
            return (HAL_GPIO_ReadPin(SIG_EXT_STOP_GPIO_Port, SIG_EXT_STOP_Pin) == active_level);
#endif
#ifdef SIG_EXT_TRIG_1_GPIO_Port
        case SIGNAL_ID_EXT_TRIG_1:
            return (HAL_GPIO_ReadPin(SIG_EXT_TRIG_1_GPIO_Port, SIG_EXT_TRIG_1_Pin) == active_level);
#endif
#ifdef SIG_EXT_TRIG_2_GPIO_Port
        case SIGNAL_ID_EXT_TRIG_2:
            return (HAL_GPIO_ReadPin(SIG_EXT_TRIG_2_GPIO_Port, SIG_EXT_TRIG_2_Pin) == active_level);
#endif
        default:
            (void)active_level;
            return false;
    }
}

/**
 * @brief  封装信号事件并通过路由器按通道分发
 */
static void MID_Signal_Report(MID_Signal_ID id, MID_Signal_EventType evt)
{
    Sys_Event_t sys_evt;
    memset(&sys_evt, 0, sizeof(sys_evt));
    sys_evt.source            = SYS_EVT_SRC_SIGNAL;
    sys_evt.ch_id             = (id == SIGNAL_ID_SAFETY_ERR) ? SYS_CH_C : SYS_CH_A;
    sys_evt.signal.id         = (uint8_t)id;
    sys_evt.signal.event_type = (uint8_t)evt;
    sys_evt.signal.count      = 0;

    (void)Sys_Router_Dispatch(&sys_evt);
}

/**
 * @brief  单路信号消抖状态机扫描
 */
static void MID_Signal_ScanSingle(MID_SIGNAL_HandleTypeDef *sig, uint32_t nowMs)
{
    bool is_phys_active = MID_Signal_ReadPhysActive(sig->ID);

    switch (sig->state) {
        case SIGNAL_ST_IDLE:
            if (is_phys_active) {
                sig->state        = SIGNAL_ST_DEBOUNCE;
                sig->debounce_cnt = 0;
            }
            break;

        case SIGNAL_ST_DEBOUNCE:
            if (is_phys_active) {
                sig->debounce_cnt++;
                uint8_t confirm_ticks =
                    (sig->ID == SIGNAL_ID_SAFETY_ERR) ? MID_SIGNAL_SAFETY_DEBOUNCE_TICKS
                                                      : MID_SIGNAL_DEBOUNCE_TICKS;
                if (sig->debounce_cnt >= confirm_ticks) {
                    sig->state             = SIGNAL_ST_ACTIVE;
                    sig->active_start_tick = nowMs;
                    sig->long_reported     = false;
                    sig->active_reported   = true;
                    MID_Signal_Report(sig->ID, MID_SIGNAL_EVT_TRIGGER);
                }
            } else {
                sig->state = SIGNAL_ST_IDLE;
            }
            break;

        case SIGNAL_ST_ACTIVE:
            if (!is_phys_active) {
                sig->state = SIGNAL_ST_IDLE;
                MID_Signal_Report(sig->ID, MID_SIGNAL_EVT_RELEASE);
            } else {
                uint32_t duration = nowMs - sig->active_start_tick;
                if (duration >= (MID_SIGNAL_LONG_TICKS * MID_SIGNAL_SCAN_PERIOD_MS)) {
                    sig->state = SIGNAL_ST_LONG_WAIT;
                    if (!sig->long_reported) {
                        sig->long_reported = true;
                        MID_Signal_Report(sig->ID, MID_SIGNAL_EVT_LONG);
                    }
                }
            }
            break;

        case SIGNAL_ST_LONG_WAIT:
            if (!is_phys_active) {
                sig->state = SIGNAL_ST_IDLE;
                MID_Signal_Report(sig->ID, MID_SIGNAL_EVT_RELEASE);
            } else {
                uint32_t duration = nowMs - sig->active_start_tick;
                if ((duration % 500u) < MID_SIGNAL_SCAN_PERIOD_MS) {
                    MID_Signal_Report(sig->ID, MID_SIGNAL_EVT_LONG_REP);
                }
            }
            break;

        default:
            sig->state = SIGNAL_ST_IDLE;
            break;
    }
}

static void MID_Signal_ScanAll(void)
{
    uint32_t nowMs = (uint32_t)xTaskGetTickCount();
    for (uint8_t i = 0; i < SIGNAL_COUNT; i++) {
        MID_Signal_ScanSingle(&mid_signals[i], nowMs);
    }
}

void MID_Signal_ScanTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();

    for (;;) {
        MID_Signal_ScanAll();
        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(MID_SIGNAL_SCAN_PERIOD_MS));
    }
}

bool MID_Signal_GetState(MID_Signal_ID id)
{
    if (id >= SIGNAL_COUNT) {
        return false;
    }
    return (mid_signals[id].state == SIGNAL_ST_ACTIVE ||
            mid_signals[id].state == SIGNAL_ST_LONG_WAIT);
}

void APP_Signal_Init(void)
{
    MID_SIGNAL_HardwareBinding();
    xTaskCreate(MID_Signal_ScanTask, "MID_SigScan", 128, NULL, 3, NULL);
}
