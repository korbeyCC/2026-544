#ifndef __MID_KEY_H
#define __MID_KEY_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "queue.h"

/* ---------------------------------- 按键 ID ---------------------------------- */
typedef enum {
    MID_KEY_ID_K1 = 0, /* 按键 1 (例如 加/设置/上) */
    MID_KEY_ID_K2,     /* 按键 2 (例如 减/下) */
    MID_KEY_ID_K3,     /* 按键 3 (例如 确认/切换) */
    MID_KEY_ID_K4,     /* 按键 4 */
    MID_KEY_ID_K5,     /* 按键 5 */
    MID_KEY_ID_K6,     /* 按键 6 */
    MID_KEY_COUNT      /* 按键总数计数 */
} MID_Key_ID;

/* ----------------------------- 按键状态机枚举 ----------------------------- */
typedef enum {
    KEY_ST_IDLE,     /* 空闲状态，无按键按下 */
    KEY_ST_DEBOUNCE, /* 消抖状态，等待稳定 */
    KEY_ST_PRESSED,  /* 已确认按下，短按判定中 */
    KEY_ST_LONG_WAIT /* 长按持续判定区 */
} MID_KeyState;

/* ------------------------------- 事件类型 ------------------------------- */
typedef enum {
    MID_KEY_EVT_NONE = 0, /* 无事件 */
    MID_KEY_EVT_PRESS,    /* 按下瞬态事件 */
    MID_KEY_EVT_RELEASE,  /* 短按抬起/释放事件 */
    MID_KEY_EVT_LONG,     /* 长按触发事件 */
    MID_KEY_EVT_LONG_REP  /* 长按连发重复事件 */
} MID_KeyEventType;

/* ------------------------- 按键控制块与消息结构体 ------------------------- */
typedef struct {
    MID_Key_ID ID;
    MID_KeyState state;
    uint8_t debounce_cnt;
    uint32_t press_start_tick;
    bool long_reported;
    bool press_reported;
} MID_KEY_HandleTypeDef;

typedef struct {
    MID_Key_ID key_id;      /* 按键 ID */
    MID_KeyEventType event; /* 按键事件类型 */
} MID_KEY_SingleKeyMsg;

/* --------------------------- 扫描时间参数 (周期数) --------------------------- */
#define MID_KEY_DEBOUNCE_TICKS  2  /* 2 * 20ms = 40ms 消抖 */
#define MID_KEY_SHORT_MAX_TICKS 40 /* 40 * 20ms = 800ms 短按上限 */
#define MID_KEY_LONG_TICKS      50 /* 50 * 20ms = 1000ms 长按门限 */

void MID_KEY_HardwareBinding(void);
void MID_Key_ScanTask(void *pvParameters);
BaseType_t MID_Key_GetSingleEvent(MID_KEY_SingleKeyMsg *msg, TickType_t wait);

#endif /* __MID_KEY_H */
