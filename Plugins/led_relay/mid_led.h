/**
 * @file    mid_led.h
 * @brief   开关量/指示灯、继电器、非阻塞闪烁与有源蜂鸣节奏通用驱动插件头文件
 * @details 100% 向下兼容模板原静态输出 API (MID_LED_Write/Toggle/AllOff)，
 *          并新增基于 10ms FreeRTOS 软件定时器 (零额外任务栈) 的非阻塞 LED 闪烁与有源蜂鸣器节拍引擎。
 */

#ifndef __MID_LED_H
#define __MID_LED_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 通用输出通道枚举 (支持最多 4 路继电器/指示灯输出)
 */
typedef enum {
    MID_OUT_1 = 0,          /**< 输出通道 1 (兼容别名 MID_LED_1) */
    MID_OUT_2,              /**< 输出通道 2 (兼容别名 MID_LED_2) */
    MID_OUT_3,              /**< 输出通道 3 */
    MID_OUT_4,              /**< 输出通道 4 */
    MID_OUT_COUNT           /**< 输出通道总数 */
} MID_LED_ID;

#define MID_LED_1     MID_OUT_1
#define MID_LED_2     MID_OUT_2
#define MID_LED_COUNT MID_OUT_COUNT

/**
 * @brief 非阻塞指示灯显示模式枚举
 */
typedef enum {
    MID_LED_MODE_OFF = 0,       /**< 常灭 */
    MID_LED_MODE_ON,            /**< 常亮 */
    MID_LED_MODE_BLINK_SLOW,    /**< 慢闪 (500ms 翻转: 提醒/待机心跳) */
    MID_LED_MODE_BLINK_FAST     /**< 快闪 (150ms 翻转: 严重故障报警) */
} MID_LedMode_t;

/**
 * @brief 非阻塞有源蜂鸣器鸣叫节拍枚举
 */
typedef enum {
    MID_BEEP_OFF = 0,           /**< 静音停止 */
    MID_BEEP_ON,                /**< 持续长鸣 (上电自检等) */
    MID_BEEP_SHORT_ONCE,        /**< 单次短鸣 (80ms: 按键/动作提示) */
    MID_BEEP_TRIPLE,            /**< 三连短鸣 (100ms 响/停 x3: 缺料/预警提示) */
    MID_BEEP_ALARM_LOOP         /**< 连续间歇鸣 (250ms 响/停循环: 报警) */
} MID_BeepPattern_t;

/** @brief 有源蜂鸣器底层电平驱动回调 (on=true 鸣叫, on=false 静音) */
typedef void (*MID_BuzzerDriver_t)(bool on);

/* =============================================================================
 * 1. 静态开关量输出接口 (原模板兼容)
 * ============================================================================= */

/**
 * @brief  初始化开关量/LED 输出、蜂鸣器节奏引擎并确保全断开安全待机态
 */
void MID_LED_Init(void);

/**
 * @brief  控制指定输出通道通断 (自动切回静态常亮/常灭模式)
 * @param  id: 通道枚举 (MID_OUT_1 ~ MID_OUT_4)
 * @param  on: true-吸合/点亮, false-断开/熄灭
 */
void MID_LED_Write(MID_LED_ID id, bool on);

/**
 * @brief  翻转指定输出通道状态
 */
void MID_LED_Toggle(MID_LED_ID id);

/**
 * @brief  读取指定输出通道当前逻辑缓存状态
 */
bool MID_LED_ReadState(MID_LED_ID id);

/**
 * @brief  一键紧急切断全部输出通道及蜂鸣器 (急停/故障联锁核心安全接口)
 */
void MID_LED_AllOff(void);

/* =============================================================================
 * 2. 非阻塞指示灯闪烁与有源蜂鸣器节拍接口 (零额外任务栈)
 * ============================================================================= */

/**
 * @brief  设置指定通道的非阻塞亮灭/慢闪/快闪模式
 * @param  id  : 通道枚举
 * @param  mode: 目标显示模式
 */
void MID_LED_SetMode(MID_LED_ID id, MID_LedMode_t mode);

/**
 * @brief  注册有源蜂鸣器底层驱动回调 (未注册时仅操作宏定义的 BUZZER_GPIO_Port 若存在)
 * @param  driver_fn: 蜂鸣器物理控制函数指针
 */
void MID_Buzzer_RegisterDriver(MID_BuzzerDriver_t driver_fn);

/**
 * @brief  设置蜂鸣器全局静音开关 (muted=true 时立即停止正在响的常规蜂鸣)
 */
void MID_Buzzer_SetMute(bool muted);

/**
 * @brief  触发非阻塞蜂鸣器节拍
 * @param  pattern    : 目标节奏枚举
 * @param  ignore_mute: true-忽略静音开关强制发声(如上电自检/强报警), false-遵循静音开关
 */
void MID_Buzzer_Trigger(MID_BeepPattern_t pattern, bool ignore_mute);

/**
 * @brief  立即停止蜂鸣器发声
 */
void MID_Buzzer_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* __MID_LED_H */
