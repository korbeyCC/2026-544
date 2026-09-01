#include "mid_Key.h"
#include "mid_TM1650.h"
#include "task.h"

static MID_KEY_HandleTypeDef mid_key[MID_KEY_COUNT];
static QueueHandle_t mid_Key_queue = NULL;
volatile uint8_t tm1650_raw_key = 0;

static void MID_KEY_InitSingle(MID_KEY_HandleTypeDef *handle, MID_Key_ID key_id)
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
    if (mid_Key_queue == NULL) {
        mid_Key_queue = xQueueCreate(8, sizeof(MID_KEY_SingleKeyMsg));
    }

    for (uint8_t i = 0; i < MID_KEY_COUNT; i++) {
        MID_KEY_InitSingle(&mid_key[i], (MID_Key_ID)i);
    }
}

static void MID_Key_ReportSingle(MID_Key_ID id, MID_KeyEventType evt)
{
    if (mid_Key_queue == NULL) return;
    MID_KEY_SingleKeyMsg msg;
    msg.key_id = id;
    msg.event  = evt;
    xQueueSend(mid_Key_queue, &msg, 0);
}

BaseType_t MID_Key_GetSingleEvent(MID_KEY_SingleKeyMsg *msg, TickType_t wait)
{
    if (mid_Key_queue == NULL) return pdFALSE;
    return xQueueReceive(mid_Key_queue, msg, wait);
}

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
                    handle->press_reported   = false;
                }
            } else {
                handle->state = KEY_ST_IDLE;
            }
            break;

        case KEY_ST_PRESSED:
            if (!pressed) {
                uint32_t duration = nowMs - handle->press_start_tick;
                if (duration <= (uint32_t)MID_KEY_SHORT_MAX_TICKS * 20) {
                    MID_Key_ReportSingle(handle->ID, MID_KEY_EVT_RELEASE);
                }
                handle->state = KEY_ST_IDLE;
            } else {
                uint32_t duration = nowMs - handle->press_start_tick;
                if (duration > (uint32_t)MID_KEY_SHORT_MAX_TICKS * 20) {
                    handle->state = KEY_ST_LONG_WAIT;
                }
                if (!handle->press_reported) {
                    handle->press_reported = true;
                    MID_Key_ReportSingle(handle->ID, MID_KEY_EVT_PRESS);
                }
            }
            break;

        case KEY_ST_LONG_WAIT:
            if (!pressed) {
                handle->state = KEY_ST_IDLE;
            } else {
                uint32_t duration = nowMs - handle->press_start_tick;
                if (!handle->long_reported && duration >= (uint32_t)MID_KEY_LONG_TICKS * 20) {
                    MID_Key_ReportSingle(handle->ID, MID_KEY_EVT_LONG);
                    handle->long_reported = true;
                } else if (handle->long_reported && duration >= (uint32_t)MID_KEY_LONG_TICKS * 20) {
                    MID_Key_ReportSingle(handle->ID, MID_KEY_EVT_LONG_REP);
                }
            }
            break;
    }
}

void MID_Key_ScanTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();

    while (1) {
        uint32_t nowMs = xTaskGetTickCount();

        /* 1. 读取 TM1650 按键扫描编码 (支持扩展 GPIO 读取) */
        uint8_t key_val = MID_TM1650_ReadKey();
        tm1650_raw_key  = key_val;

        /* 2. 解码映射为 6 个按键状态 (按下为 true，释放为 false) */
        bool virtual_k1 = (key_val == 84);  /* K1 */
        bool virtual_k2 = (key_val == 92);  /* K2 */
        bool virtual_k3 = (key_val == 100); /* K3 */
        bool virtual_k4 = (key_val == 108); /* K4 */
        bool virtual_k5 = (key_val == 76);  /* K5 */
        bool virtual_k6 = (key_val == 68);  /* K6 */

        /* 3. 逐个推进状态机 */
        MID_Key_ScanSingleKey(&mid_key[MID_KEY_ID_K1], virtual_k1, nowMs);
        MID_Key_ScanSingleKey(&mid_key[MID_KEY_ID_K2], virtual_k2, nowMs);
        MID_Key_ScanSingleKey(&mid_key[MID_KEY_ID_K3], virtual_k3, nowMs);
        MID_Key_ScanSingleKey(&mid_key[MID_KEY_ID_K4], virtual_k4, nowMs);
        MID_Key_ScanSingleKey(&mid_key[MID_KEY_ID_K5], virtual_k5, nowMs);
        MID_Key_ScanSingleKey(&mid_key[MID_KEY_ID_K6], virtual_k6, nowMs);

        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(20));
    }
}
