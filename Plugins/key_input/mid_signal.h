#ifndef __MID_SIGNAL_H
#define __MID_SIGNAL_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "queue.h"

/* -------------------------------- 外接/遥控信号 ID -------------------------------- */
typedef enum {
    MID_SIGNAL_REMOT_1 = 0, /* 遥控通道 1 */
    MID_SIGNAL_REMOT_2,     /* 遥控通道 2 */
    MID_SIGNAL_REMOT_3,     /* 遥控通道 3 */
    MID_SIGNAL_REMOT_4,     /* 遥控通道 4 */
    MID_SIGNAL_REMOT_5,     /* 遥控通道 5 */
    MID_SIGNAL_EXT_DOWN,    /* 外接触点/按键下 */
    MID_SIGNAL_EXT_UP,      /* 外接触点/按键上 */
    MID_SIGNAL_COUNT        /* 信号总数 */
} MID_Signal_ID;

/* ----------------------------- 信号状态机枚举 ----------------------------- */
typedef enum {
    SIGNAL_ST_IDLE,     /* 空闲，无信号有效 */
    SIGNAL_ST_DEBOUNCE, /* 消抖中，等待信号稳定 */
    SIGNAL_ST_ACTIVE,   /* 确认触发生效 (短触发) */
    SIGNAL_ST_LONG_WAIT /* 持续长触发判定区 */
} MID_SignalState;

/* ------------------------------- 事件类型 ------------------------------- */
typedef enum {
    MID_SIGNAL_EVT_NONE = 0,
    MID_SIGNAL_EVT_TRIGGER,  /* 触发瞬态事件 */
    MID_SIGNAL_EVT_RELEASE,  /* 撤销/释放事件 */
    MID_SIGNAL_EVT_LONG,     /* 持续长有效事件 */
    MID_SIGNAL_EVT_LONG_REP  /* 长有效连发事件 */
} MID_Signal_EventType;

/* ------------------------- 信号控制块与消息结构体 ------------------------- */
typedef struct {
    MID_Signal_ID ID;
    MID_SignalState state;
    uint8_t debounce_cnt;
    uint32_t active_start_tick;
    bool long_reported;
    bool active_reported;
} MID_SIGNAL_HandleTypeDef;

typedef struct {
    MID_Signal_ID signal_id;
    MID_Signal_EventType event;
} MID_SIGNAL_Msg;

/* --------------------------- 扫描时间参数 (周期数) --------------------------- */
#define MID_SIGNAL_DEBOUNCE_TICKS  2  /* 2 * 10ms = 20ms 消抖 */
#define MID_SIGNAL_SHORT_MAX_TICKS 40 /* 40 * 10ms = 400ms 短触发上限 */
#define MID_SIGNAL_LONG_TICKS      50 /* 50 * 10ms = 500ms 长触发门限 */

void MID_SIGNAL_HardwareBinding(void);
void MID_Signal_ScanTask(void *pvParameters);
BaseType_t MID_Signal_GetEvent(MID_SIGNAL_Msg *msg, TickType_t wait);
bool MID_Signal_GetRawState(MID_Signal_ID id);

#endif /* __MID_SIGNAL_H */
