/**
 * @file    app_light_engine.h
 * @brief   2026-544 50Hz 四层球面压感灯光引擎接口 (1:1 移植自 Tools/sim_sphere.py)
 * @details 核心架构：
 *          - 双节拍解耦：检测 APP_FSR 100ms 新帧时原子推进状态机；每 20ms (50fps) 推进动画与四层合成；
 *          - 第 1 层：全局三状态机 (STANDBY / ACTIVE / RECOVERING)，Q8 定点防阻尼截断卡死；
 *          - 第 2 层：10 光区独立三状态机 (IDLE / ACTIVE / RECOVERING)，防过冲反转补色，支持单指/全松手余光；
 *          - 第 3 层：8 槽静态涟漪池，200ms 全局保护、追加衰减 ×1.5 (速度不变)、尾段 Smoothstep 缓出；
 *          - 第 4 层：终审钳位 -> 行亮度硬上限 -> 按 output_mode (150全串/10珠窥视/10珠跟列) 提交 DMA。
 */

#ifndef __APP_LIGHT_ENGINE_H
#define __APP_LIGHT_ENGINE_H

#include "app_cfg.h"
#include "app_sphere_cfg.h"
#include "app_color_fx.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 状态机枚举与对外状态快照 (兼容蓝牙协议 0x14 状态查询)
 * ============================================================================= */

/**
 * @brief 全局灯光状态枚举
 */
typedef enum {
    LIGHT_GLOBAL_STANDBY    = 0u, /* 待机 / 传统灯效模式 */
    LIGHT_GLOBAL_ACTIVE     = 1u, /* 压感激活态 */
    LIGHT_GLOBAL_RECOVERING = 2u  /* 全局余光恢复态 (2~5s 平滑融入待机实时色) */
} APP_LightGlobalState_t;

/**
 * @brief 单个光区状态枚举
 */
typedef enum {
    LIGHT_ZONE_IDLE       = 0u, /* 空闲，跟随全局底色 */
    LIGHT_ZONE_ACTIVE     = 1u, /* 受压，实时泛白 + 维护深度基线与单路锁 */
    LIGHT_ZONE_RECOVERING = 2u  /* 单区松手，在 2~5s 内平滑褪回此刻实时全局底色 */
} APP_LightZoneState_t;

/**
 * @brief 运行状态只读快照 (供蓝牙 0x14 查询与 Keil Watch 观测)
 */
typedef struct {
    uint8_t    global_state;    /* APP_LightGlobalState_t */
    uint8_t    trad_mode;       /* 当前后台传统模式 APP_TradMode_t */
    uint16_t   trad_remain_s;   /* 传统模式剩余秒数 (默认无限呼吸时为 0) */
    uint16_t   max_pressure;    /* 当前 10 路最大归一化压力 (0 ~ 1000) */
    uint8_t    active_ripples;  /* 当前活跃涟漪个数 (0 ~ 8) */
    uint16_t   guard_remain_ms; /* 全局 200ms 涟漪保护窗剩余时长 (ms) */
    uint8_t    focus_zone;      /* 最近被按压的光区编号 (供自动跟列模式使用) */
    APP_Rgb8_t curr_base_rgb;   /* 当前全局底色 RGB */
    uint8_t    zone_states[SPHERE_ZONES]; /* 10 个光区当前状态 */
} APP_LightStatus_t;

/* =============================================================================
 * 2. Keil Watch 调试观测与虚拟压力注入变量 (受 APP_CFG_ENABLE_DEBUG_WATCH 控制)
 * ============================================================================= */
#if APP_CFG_ENABLE_DEBUG_WATCH
extern APP_LightStatus_t g_light_debug;                    /* Keil Watch 引擎实时状态看板 */
extern volatile uint8_t  g_light_sim_en;                   /* 0=读真实压感; 1=注入 g_light_sim_p 虚拟压力 */
extern volatile uint16_t g_light_sim_p[SPHERE_ZONES];      /* 虚拟压力千分比 (0 ~ 1000) */
#endif

/* =============================================================================
 * 3. 导出控制与周期调度 API
 * ============================================================================= */

/**
 * @brief  初始化四层球面灯光引擎 (复位全局/光区状态机、涟漪池与默认 4s 白呼吸)
 * @param  无
 * @retval 无
 */
void APP_LightEngine_Init(void);

/**
 * @brief  50Hz (每 20ms) 引擎主步进：同步 100ms 压感逻辑、推进四层合成并触发 WS2812B DMA 刷新
 * @param  无
 * @retval 无
 */
void APP_LightEngine_Tick20ms(void);

/**
 * @brief  获取当前引擎运行状态只读快照 (供蓝牙 0x14 指令调用)
 * @param  out: 输出状态结构体指针
 * @retval 无
 */
void APP_LightEngine_GetStatus(APP_LightStatus_t *out);

/* ---------------- 传统模式蓝牙控制接口 (对应规格书 0x10 ~ 0x13) ---------------- */

/**
 * @brief  设置单色常亮模式 (0x10)
 * @param  color     : 目标 RGB
 * @param  bri_pct   : 亮度 (0 ~ 100)
 * @param  duration_s: 持续时长 (秒，自动钳位至 1800)
 * @param  fade_ms   : 平滑过渡时长 (ms)
 * @retval 无
 */
void APP_LightEngine_SetSolid(APP_Rgb8_t color, uint8_t bri_pct,
                              uint16_t duration_s, uint16_t fade_ms);

/**
 * @brief  设置单色呼吸模式 (0x11)
 * @param  color      : 目标 RGB
 * @param  bri_min_pct: 呼吸最低亮度 (0 ~ 100)
 * @param  bri_max_pct: 呼吸最高亮度 (0 ~ 100)
 * @param  period_ms  : 呼吸周期 (500 ~ 20000 ms)
 * @param  duration_s : 持续时长 (秒，自动钳位至 1800)
 * @retval 无
 */
void APP_LightEngine_SetBreath(APP_Rgb8_t color, uint8_t bri_min_pct, uint8_t bri_max_pct,
                               uint16_t period_ms, uint16_t duration_s);

/**
 * @brief  设置多色变幻模式 (0x12，2~16 色)
 * @param  colors    : 颜色数组指针
 * @param  count     : 颜色个数 (2 ~ 16)
 * @param  sub_mode  : 子模式 (0=150ms快切, 1=无极过渡, 2=呼吸谷底换色)
 * @param  bri_pct   : 整体亮度 (0 ~ 100)
 * @param  step_ms   : 单色周期 (200 ~ 30000 ms)
 * @param  duration_s: 持续时长 (秒，自动钳位至 1800)
 * @retval true-设置成功; false-参数非法
 */
bool APP_LightEngine_SetMultiColor(const APP_Rgb8_t *colors, uint8_t count,
                                   uint8_t sub_mode, uint8_t bri_pct,
                                   uint16_t step_ms, uint16_t duration_s);

/**
 * @brief  执行模式快捷控制动作 (0x13)
 * @param  action : 0=熄灯待机, 1=恢复默认白色呼吸, 2=立即结束余光回到待机
 * @param  fade_ms: 渐变过渡时长 (ms)
 * @retval true-成功; false-无效动作码
 */
bool APP_LightEngine_QuickAction(uint8_t action, uint16_t fade_ms);

#ifdef __cplusplus
}
#endif

#endif /* __APP_LIGHT_ENGINE_H */
