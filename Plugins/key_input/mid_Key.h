/**
 * @file    mid_Key.h
 * @brief   物理/矩阵按键输入插件头文件 (事件路由器直调版)
 * @note    支持独立硬件扫描源注入 (如直接 GPIO 或 TM1650 矩阵)，
 *          通过消抖状态机识别 PRESS / RELEASE / LONG / LONG_REP 并投递至 SYS_CH_A。
 */

#ifndef __MID_KEY_H
#define __MID_KEY_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 按键 ID 枚举定义
 * ============================================================================= */
typedef enum {
    MID_KEY_ID_K1 = 0,     /**< 按键 1 (例如 启动/加/上) */
    MID_KEY_ID_K2,         /**< 按键 2 (例如 停止/减/下) */
    MID_KEY_ID_K3,         /**< 按键 3 (例如 确认/切换) */
    MID_KEY_ID_K4,         /**< 按键 4 */
    MID_KEY_ID_K5,         /**< 按键 5 */
    MID_KEY_ID_K6,         /**< 按键 6 (例如 长按进入/退出设置) */
    MID_KEY_COUNT          /**< 按键总数 */
} MID_Key_ID;

/* =============================================================================
 * 2. 按键状态机与事件类型定义
 * ============================================================================= */
typedef enum {
    KEY_ST_IDLE = 0,       /**< 空闲状态，无按键按下 */
    KEY_ST_DEBOUNCE,       /**< 按下消抖确认中 */
    KEY_ST_PRESSED,        /**< 已确认按下，短按判定区 */
    KEY_ST_LONG_WAIT       /**< 长按判定与连发区 */
} MID_KeyState;

typedef enum {
    MID_KEY_EVT_NONE = 0,  /**< 无事件 */
    MID_KEY_EVT_PRESS,     /**< 按下确认瞬态事件 */
    MID_KEY_EVT_RELEASE,   /**< 短按释放事件 */
    MID_KEY_EVT_LONG,      /**< 长按触发事件 */
    MID_KEY_EVT_LONG_REP   /**< 长按连发事件 */
} MID_KeyEventType;

/* 兼容历史拼写别名 */
#define MID_KEY_EVT_LEASS     MID_KEY_EVT_RELEASE
#define MID_KEY_EVT_Long_REP  MID_KEY_EVT_LONG_REP

/* =============================================================================
 * 3. 按键控制块与时间参数 (扫描周期 20ms)
 * ============================================================================= */
#define MID_KEY_SCAN_PERIOD_MS  20u /**< 扫描任务周期 (ms) */
#define MID_KEY_DEBOUNCE_TICKS  2u  /**< 按下/释放消抖次数 (2 * 20ms = 40ms) */
#define MID_KEY_LONG_TICKS      40u /**< 长按判定阈值 (40 * 20ms = 800ms) */
#define MID_KEY_REPEAT_TICKS    8u  /**< 长按连发间隔 (8 * 20ms = 160ms) */

typedef struct {
    MID_Key_ID   ID;
    MID_KeyState state;
    uint8_t      debounce_cnt;
    uint32_t     press_start_tick;
    bool         long_reported;
    bool         press_reported;
} MID_KEY_HandleTypeDef;

/**
 * @brief 按键位图读取回调原型 (bit i == 1 表示第 i 号按键当前处于按下状态)
 */
typedef uint32_t (*MID_Key_ReadMaskCb_t)(void);

/* =============================================================================
 * 4. 核心接口声明 (零宏侵入)
 * ============================================================================= */

/**
 * @brief  初始化按键状态机与硬件状态
 */
void MID_KEY_HardwareBinding(void);

/**
 * @brief  注册外部按键位图读取回调 (解耦 GPIO 与 TM1650/I2C 扩展扫描)
 */
void MID_Key_RegisterMaskReader(MID_Key_ReadMaskCb_t cb);

/**
 * @brief  初始化按键输入插件 (硬件绑定 + 自闭环创生 20ms 扫描任务)
 */
void APP_Key_Init(void);

/**
 * @brief  按键扫描任务函数
 */
void MID_Key_ScanTask(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* __MID_KEY_H */
