/**
 * @file    mid_signal.h
 * @brief   开关量/光耦隔离信号输入插件头文件 (通用模板)
 * @note    负责外部干接点与光耦信号消抖采样，并按事件类型自动分流至路由器：
 *          - SIGNAL_ID_SAFETY_ERR (安全故障/急停/相序): 10ms 快速确认并直达 SYS_CH_C 安全通知通道；
 *          - 其余常规启动/停止/触发信号: 40ms 稳定消抖并投递至 SYS_CH_A 控制队列通道。
 */

#ifndef __MID_SIGNAL_H
#define __MID_SIGNAL_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 开关量信号 ID 枚举定义 (新项目按需裁剪或扩展)
 * ============================================================================= */
typedef enum {
    SIGNAL_ID_SAFETY_ERR = 0,   /**< 快速安全故障/急停/相序保护信号 (路由至 SYS_CH_C) */
    SIGNAL_ID_EXT_START,        /**< 外接启动按键/触发输入 (路由至 SYS_CH_A) */
    SIGNAL_ID_EXT_STOP,         /**< 外接停止按键/触发输入 (路由至 SYS_CH_A) */
    SIGNAL_ID_EXT_TRIG_1,       /**< 预留外接输入信号 1 (路由至 SYS_CH_A) */
    SIGNAL_ID_EXT_TRIG_2,       /**< 预留外接输入信号 2 (路由至 SYS_CH_A) */
    SIGNAL_COUNT                /**< 有效开关量输入总数 */
} MID_Signal_ID;

#define MID_SIGNAL_COUNT        SIGNAL_COUNT

/* =============================================================================
 * 2. 时间与消抖滤波参数 (扫描周期 5ms)
 * ============================================================================= */
#define MID_SIGNAL_SCAN_PERIOD_MS       5   /**< 信号轮询扫描周期 (5ms) */
#define MID_SIGNAL_DEBOUNCE_TICKS       8   /**< 普通信号消抖: 8 * 5ms = 40ms */
#define MID_SIGNAL_SAFETY_DEBOUNCE_TICKS 2  /**< 安全故障确认: 2 * 5ms = 10ms 快速响应 */
#define MID_SIGNAL_SHORT_MAX_TICKS      40  /**< 短触发上限 (40 * 5ms = 200ms) */
#define MID_SIGNAL_LONG_TICKS           200 /**< 长有效阈值 (200 * 5ms = 1000ms) */

/* =============================================================================
 * 3. 信号状态与事件定义
 * ============================================================================= */
typedef enum {
    SIGNAL_ST_IDLE = 0,         /**< 空闲: 无有效触发信号 */
    SIGNAL_ST_DEBOUNCE,         /**< 消抖滤波中 */
    SIGNAL_ST_ACTIVE,           /**< 确认生效: 信号已有效触发 */
    SIGNAL_ST_LONG_WAIT         /**< 持续有效长判定区 */
} MID_SignalState;

typedef enum {
    MID_SIGNAL_EVT_NONE = 0,
    MID_SIGNAL_EVT_TRIGGER,     /**< 信号有效触发 */
    MID_SIGNAL_EVT_RELEASE,     /**< 信号撤销释放 */
    MID_SIGNAL_EVT_LONG,        /**< 信号持续长有效 */
    MID_SIGNAL_EVT_LONG_REP     /**< 持续长有效周期心跳 */
} MID_Signal_EventType;

typedef struct {
    MID_Signal_ID   ID;
    MID_SignalState state;
    uint8_t         debounce_cnt;
    uint32_t        active_start_tick;
    bool            active_high;      /**< 极性配置: false-低电平有效(默认光耦下拉), true-高电平有效 */
    bool            long_reported;
    bool            active_reported;
} MID_SIGNAL_HandleTypeDef;

/* =============================================================================
 * 4. 核心接口声明 (零宏侵入)
 * ============================================================================= */

/**
 * @brief  初始化开关量硬件状态机控制块 (引脚由 CubeMX 或外部初始化)
 */
void MID_SIGNAL_HardwareBinding(void);

/**
 * @brief  初始化开关量信号输入插件 (硬件绑定 + 自闭环创生 5ms 扫描滤波任务)
 */
void APP_Signal_Init(void);

/**
 * @brief  开关量信号扫描与消抖处理任务函数
 */
void MID_Signal_ScanTask(void *pvParameters);

/**
 * @brief  动态配置指定通道的有效电平极性 (false: 低电平有效, true: 高电平有效)
 */
void MID_Signal_SetActiveHigh(MID_Signal_ID id, bool active_high);

/**
 * @brief  获取指定输入信号经过消抖后的稳定逻辑状态
 * @retval true-处于有效激活状态, false-处于空闲释放状态
 */
bool MID_Signal_GetState(MID_Signal_ID id);

/**
 * @brief  直接读取物理引脚当前输入电平是否有效 (无需等待消抖, 供故障复位前核验)
 */
bool MID_Signal_ReadPhysActive(MID_Signal_ID id);

#ifdef __cplusplus
}
#endif

#endif /* __MID_SIGNAL_H */
