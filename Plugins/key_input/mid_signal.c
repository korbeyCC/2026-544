#include "mid_signal.h"
#include "task.h"

static MID_SIGNAL_HandleTypeDef mid_signal[MID_SIGNAL_COUNT];
static QueueHandle_t mid_signal_queue = NULL;

static void MID_Signal_InitSingle(MID_SIGNAL_HandleTypeDef *handle, MID_Signal_ID signal_id)
{
    handle->ID                = signal_id;
    handle->state             = SIGNAL_ST_IDLE;
    handle->debounce_cnt      = 0;
    handle->active_start_tick = 0;
    handle->long_reported     = false;
    handle->active_reported   = false;
}

void MID_SIGNAL_HardwareBinding(void)
{
    if (mid_signal_queue == NULL) {
        mid_signal_queue = xQueueCreate(8, sizeof(MID_SIGNAL_Msg));
    }

    for (uint8_t i = 0; i < MID_SIGNAL_COUNT; i++) {
        MID_Signal_InitSingle(&mid_signal[i], (MID_Signal_ID)i);
    }
}

/**
 * @brief  读取外接信号当前物理电平状态 (低电平/有效触发返回 true)
 * @note   可根据硬件实际连接引脚在 main.h 中定义
 */
bool MID_Signal_GetRawState(MID_Signal_ID id)
{
    switch (id) {
#ifdef REMOT_1_GPIO_Port
        case MID_SIGNAL_REMOT_1: return (HAL_GPIO_ReadPin(REMOT_1_GPIO_Port, REMOT_1_Pin) == GPIO_PIN_RESET);
#endif
#ifdef REMOT_2_GPIO_Port
        case MID_SIGNAL_REMOT_2: return (HAL_GPIO_ReadPin(REMOT_2_GPIO_Port, REMOT_2_Pin) == GPIO_PIN_RESET);
#endif
#ifdef REMOT_3_GPIO_Port
        case MID_SIGNAL_REMOT_3: return (HAL_GPIO_ReadPin(REMOT_3_GPIO_Port, REMOT_3_Pin) == GPIO_PIN_RESET);
#endif
#ifdef REMOT_4_GPIO_Port
        case MID_SIGNAL_REMOT_4: return (HAL_GPIO_ReadPin(REMOT_4_GPIO_Port, REMOT_4_Pin) == GPIO_PIN_RESET);
#endif
#ifdef REMOT_5_GPIO_Port
        case MID_SIGNAL_REMOT_5: return (HAL_GPIO_ReadPin(REMOT_5_GPIO_Port, REMOT_5_Pin) == GPIO_PIN_RESET);
#endif
#ifdef EXT_DOWN_GPIO_Port
        case MID_SIGNAL_EXT_DOWN: return (HAL_GPIO_ReadPin(EXT_DOWN_GPIO_Port, EXT_DOWN_Pin) == GPIO_PIN_RESET);
#endif
#ifdef EXT_UP_GPIO_Port
        case MID_SIGNAL_EXT_UP: return (HAL_GPIO_ReadPin(EXT_UP_GPIO_Port, EXT_UP_Pin) == GPIO_PIN_RESET);
#endif
        default: return false;
    }
}

static void MID_Signal_ReportSingle(MID_Signal_ID id, MID_Signal_EventType evt)
{
    if (mid_signal_queue == NULL) return;
    MID_SIGNAL_Msg msg;
    msg.signal_id = id;
    msg.event     = evt;
    xQueueSend(mid_signal_queue, &msg, 0);
}

BaseType_t MID_Signal_GetEvent(MID_SIGNAL_Msg *msg, TickType_t wait)
{
    if (mid_signal_queue == NULL) return pdFALSE;
    return xQueueReceive(mid_signal_queue, msg, wait);
}

static void MID_Signal_ScanSingle(MID_SIGNAL_HandleTypeDef *handle, bool active, uint32_t nowMs)
{
    switch (handle->state) {
        case SIGNAL_ST_IDLE:
            if (active) {
                handle->state        = SIGNAL_ST_DEBOUNCE;
                handle->debounce_cnt = 0;
            }
            break;

        case SIGNAL_ST_DEBOUNCE:
            if (active) {
                handle->debounce_cnt++;
                if (handle->debounce_cnt >= MID_SIGNAL_DEBOUNCE_TICKS) {
                    handle->state             = SIGNAL_ST_ACTIVE;
                    handle->active_start_tick = nowMs;
                    handle->long_reported     = false;
                    handle->active_reported   = false;
                }
            } else {
                handle->state = SIGNAL_ST_IDLE;
            }
            break;

        case SIGNAL_ST_ACTIVE:
            if (!active) {
                uint32_t duration = nowMs - handle->active_start_tick;
                if (duration <= (uint32_t)MID_SIGNAL_SHORT_MAX_TICKS * 10) {
                    MID_Signal_ReportSingle(handle->ID, MID_SIGNAL_EVT_RELEASE);
                }
                handle->state = SIGNAL_ST_IDLE;
            } else {
                uint32_t duration = nowMs - handle->active_start_tick;
                if (duration > (uint32_t)MID_SIGNAL_SHORT_MAX_TICKS * 10) {
                    handle->state = SIGNAL_ST_LONG_WAIT;
                }
                if (!handle->active_reported) {
                    handle->active_reported = true;
                    MID_Signal_ReportSingle(handle->ID, MID_SIGNAL_EVT_TRIGGER);
                }
            }
            break;

        case SIGNAL_ST_LONG_WAIT:
            if (!active) {
                handle->state = SIGNAL_ST_IDLE;
            } else {
                uint32_t duration = nowMs - handle->active_start_tick;
                if (!handle->long_reported && duration >= (uint32_t)MID_SIGNAL_LONG_TICKS * 10) {
                    MID_Signal_ReportSingle(handle->ID, MID_SIGNAL_EVT_LONG);
                    handle->long_reported = true;
                } else if (handle->long_reported && duration >= (uint32_t)MID_SIGNAL_LONG_TICKS * 10) {
                    MID_Signal_ReportSingle(handle->ID, MID_SIGNAL_EVT_LONG_REP);
                }
            }
            break;
    }
}

void MID_Signal_ScanTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();

    while (1) {
        uint32_t nowMs = xTaskGetTickCount();

        for (uint8_t i = 0; i < MID_SIGNAL_COUNT; i++) {
            bool raw_active = MID_Signal_GetRawState((MID_Signal_ID)i);
            MID_Signal_ScanSingle(&mid_signal[i], raw_active, nowMs);
        }

        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(10));
    }
}
