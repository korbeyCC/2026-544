/**
 * @file    app_color_fx.h
 * @brief   2026-544 压感 HSL 色环映射、纯整型插值与传统灯效生成器接口
 * @details 纯 32 位定点整型实现，零 math.h (sinf/cosf/powf) 依赖：
 *          1. 严格复现《集成电路软件需求v2.txt》4.a 与 Tools/sim_sphere.py 的 pressureColor()；
 *          2. 内置 65 点半周期余弦表实现平滑呼吸曲线；
 *          3. 完整支持规格书第 4 章全部 4 种传统模式 (0x00~0x03) 及 1800s 最大时长钳位。
 */

#ifndef __APP_COLOR_FX_H
#define __APP_COLOR_FX_H

#include "app_sphere_cfg.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 色彩与传统模式数据结构
 * ============================================================================= */
#define APP_TRAD_MAX_COLORS     16u /* 规格书第 4 章多色变幻最多支持 16 色 */

/**
 * @brief 标准 8-bit RGB 颜色结构
 */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} APP_Rgb8_t;

/**
 * @brief Q8 定点 RGB 颜色结构 (低 8 位小数，防止阻尼追随低位截断卡死)
 */
typedef struct {
    int32_t r;
    int32_t g;
    int32_t b;
} APP_RgbQ8_t;

/**
 * @brief 传统灯效模式 ID (严格对应规格书第 4 章 / 蓝牙协议 0x10~0x12)
 */
typedef enum {
    APP_TRAD_MODE_OFF        = 0x00u, /* 熄灯待机 */
    APP_TRAD_MODE_SOLID      = 0x01u, /* 单色常亮 */
    APP_TRAD_MODE_BREATH     = 0x02u, /* 单色呼吸 (开机默认 4s 白色呼吸) */
    APP_TRAD_MODE_MULTICOLOR = 0x03u  /* 2~16 色多色变幻 */
} APP_TradMode_t;

/**
 * @brief 多色变幻子模式枚举
 */
typedef enum {
    APP_TRAD_MULTI_FAST_CUT = 0u, /* 150ms 快速 lerp 切色 */
    APP_TRAD_MULTI_SMOOTH   = 1u, /* 全周期无极自然过渡 */
    APP_TRAD_MULTI_BREATH   = 2u  /* 呼吸式无极过渡 (亮度谷底换色) */
} APP_TradMultiSub_t;

/**
 * @brief 传统灯效生成器运行上下文
 */
typedef struct {
    uint8_t    mode;                        /* APP_TradMode_t */
    uint8_t    sub_mode;                    /* 多色子模式 APP_TradMultiSub_t */
    bool       is_default_standby;          /* true=开机默认无限循环白呼吸或熄灯待机 */
    uint8_t    color_count;                 /* 有效颜色数 (1 ~ 16) */
    APP_Rgb8_t colors[APP_TRAD_MAX_COLORS]; /* 调色板 */
    uint8_t    bri_min_pct;                 /* 呼吸最低亮度 (0 ~ 100) */
    uint8_t    bri_max_pct;                 /* 常亮/呼吸最高亮度 (0 ~ 100) */
    uint16_t   period_ms;                   /* 呼吸周期或单色停留周期 (ms) */
    uint32_t   remain_ms;                   /* 剩余倒计时 (ms，默认无限时为 0) */
    uint32_t   phase_ms;                    /* 当前周期内已走相位 (ms) */
    uint8_t    cur_color_idx;               /* 多色模式当前颜色下标 */
    APP_Rgb8_t fade_start_rgb;              /* 淡入/淡出起点色 */
    APP_Rgb8_t last_out_rgb;                /* 上一帧输出色 (供切模式平滑衔接) */
    uint16_t   fade_ms;                     /* 过渡总时长 (ms) */
    uint16_t   fade_elapsed_ms;             /* 过渡已走时长 (ms) */
} APP_TradFx_t;

/* =============================================================================
 * 2. 色彩数学与传统灯效导出接口
 * ============================================================================= */

/**
 * @brief  将归一化压力 (0~1000) 严格按需求 4.a HSL 色环映射为含背景亮度系数的底色 RGB
 * @param  p_permille     : 归一化压力千分比 (0 ~ 1000)
 * @param  bg_scale_min_q8: 轻压底色亮度系数 (Q8, 0 ~ 256, 默认 154 = 0.60)
 * @param  bg_scale_max_q8: 满压底色亮度系数 (Q8, 0 ~ 256, 默认 200 = 0.78)
 * @param  out            : 输出 RGB 指针
 * @retval 无
 */
void APP_Color_PressureToBaseRgb(uint16_t p_permille,
                                 uint16_t bg_scale_min_q8,
                                 uint16_t bg_scale_max_q8,
                                 APP_Rgb8_t *out);

/**
 * @brief  8-bit RGB 线性插值 (纯整型 Q8 进度 0~256)
 * @param  a   : 起点色指针
 * @param  b   : 终点色指针
 * @param  t_q8: 归一化进度 (0 = 全 a, 256 = 全 b)
 * @param  out : 输出插值色指针
 * @retval 无
 */
void APP_Color_LerpRgb8(const APP_Rgb8_t *a, const APP_Rgb8_t *b,
                        uint16_t t_q8, APP_Rgb8_t *out);

/**
 * @brief  查表计算余弦呼吸相位 0.5 * (1 - cos(2*pi*phase/period))，输出 Q8 (0 ~ 256)
 * @param  phase_ms : 当前周期内经过时间 (ms)
 * @param  period_ms: 完整呼吸周期 (ms)
 * @retval 呼吸强度相位 (0 = 谷底, 256 = 波峰)
 */
uint16_t APP_Color_BreathPhaseQ8(uint32_t phase_ms, uint16_t period_ms);

/**
 * @brief  将传统灯效器复位为默认 4s 白色呼吸待机 (15% ~ 55% 无限循环)
 * @param  fx: 传统灯效上下文指针
 * @retval 无
 */
void APP_TradFx_SetDefaultBreath(APP_TradFx_t *fx);

/**
 * @brief  设置为熄灯待机模式 (0x00)
 * @param  fx     : 传统灯效上下文指针
 * @param  fade_ms: 渐变熄灭时长 (ms)
 * @retval 无
 */
void APP_TradFx_SetOff(APP_TradFx_t *fx, uint16_t fade_ms);

/**
 * @brief  设置为单色常亮模式 (0x01，持续时间自动钳位至 1800s)
 * @param  fx        : 传统灯效上下文指针
 * @param  color     : 目标色 RGB
 * @param  bri_pct   : 亮度 (0 ~ 100)
 * @param  duration_s: 持续时长 (秒，0 或 >1800 自动钳位至 1800)
 * @param  fade_ms   : 平滑过渡时长 (ms)
 * @retval 无
 */
void APP_TradFx_SetSolid(APP_TradFx_t *fx, APP_Rgb8_t color, uint8_t bri_pct,
                         uint16_t duration_s, uint16_t fade_ms);

/**
 * @brief  设置为单色呼吸模式 (0x02，持续时间自动钳位至 1800s)
 * @param  fx         : 传统灯效上下文指针
 * @param  color      : 目标色 RGB
 * @param  bri_min_pct: 最低亮度 (0 ~ 100)
 * @param  bri_max_pct: 最高亮度 (0 ~ 100)
 * @param  period_ms  : 周期 (500 ~ 20000 ms)
 * @param  duration_s : 持续时长 (秒，0 或 >1800 自动钳位至 1800)
 * @retval 无
 */
void APP_TradFx_SetBreath(APP_TradFx_t *fx, APP_Rgb8_t color,
                          uint8_t bri_min_pct, uint8_t bri_max_pct,
                          uint16_t period_ms, uint16_t duration_s);

/**
 * @brief  设置为多色变幻模式 (0x03，2~16 色，持续时间自动钳位至 1800s)
 * @param  fx        : 传统灯效上下文指针
 * @param  colors    : 颜色数组指针
 * @param  count     : 颜色个数 (2 ~ 16)
 * @param  sub_mode  : 子模式 (0=150ms快切, 1=无极过渡, 2=呼吸谷底换色)
 * @param  bri_pct   : 整体亮度 (0 ~ 100)
 * @param  step_ms   : 单色持续/过渡周期 (200 ~ 30000 ms)
 * @param  duration_s: 持续时长 (秒，0 或 >1800 自动钳位至 1800)
 * @retval true-设置成功; false-参数非法
 */
bool APP_TradFx_SetMultiColor(APP_TradFx_t *fx, const APP_Rgb8_t *colors, uint8_t count,
                              uint8_t sub_mode, uint8_t bri_pct,
                              uint16_t step_ms, uint16_t duration_s);

/**
 * @brief  每帧推进传统灯效生成器并输出此刻实时待机 RGB
 * @param  fx   : 传统灯效上下文指针
 * @param  dt_ms: 帧间隔 (ms，通常 20)
 * @param  out  : 输出此刻待机 RGB 指针
 * @retval 无
 */
void APP_TradFx_Step(APP_TradFx_t *fx, uint16_t dt_ms, APP_Rgb8_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __APP_COLOR_FX_H */
