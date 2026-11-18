/**
 * @file    mid_led.h
 * @brief   开关量/指示灯与继电器通用输出驱动插件头文件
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
 * @brief  初始化开关量/LED 输出并确保全断开安全待机态
 */
void MID_LED_Init(void);

/**
 * @brief  控制指定输出通道通断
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
 * @brief  一键紧急切断全部输出通道 (急停/故障联锁核心安全接口)
 */
void MID_LED_AllOff(void);

#ifdef __cplusplus
}
#endif

#endif /* __MID_LED_H */
