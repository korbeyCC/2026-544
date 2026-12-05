/**
 * @file    app_sphere_cfg.h
 * @brief   2026-544 球面灯阵物理映射、行亮度硬上限与四层渲染可调参数配置
 * @details 参数与 Tools/sim_sphere.py 黄金参考版 1:1 对齐；
 *          通过 g_light_tuning 暴露在线调参接口，供 Keil Watch 与蓝牙 0x31 共用。
 */

#ifndef __APP_SPHERE_CFG_H
#define __APP_SPHERE_CFG_H

#include "app_sphere_lut.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 灯带物理输出拓扑模式 (零伪输出层，编译期/运行期实时切换)
 *    0 (SPHERE_OUT_FULL_150)  : 正式 150 颗全串输出 (接当前 10 颗并联样带时 LED0~9 天然即第 0 列)
 *    1 (SPHERE_OUT_PEEK_10)   : 10 颗样带窥视窗，将 g_peek_logic_idx[10] 输出到物理 LED0~9
 *    2 (SPHERE_OUT_AUTO_COL10): 10 颗样带自动跟列，自动切到最近受压光区所在列输出到 LED0~9
 * ============================================================================= */
#define SPHERE_OUT_FULL_150             0u
#define SPHERE_OUT_PEEK_10              1u
#define SPHERE_OUT_AUTO_COL10           2u

/* 默认输出模式与走线方向 (0=每列从上到下顺接, 1=奇偶列 Z 字蛇形折返) */
#define SPHERE_DEFAULT_OUTPUT_MODE      SPHERE_OUT_FULL_150
#define SPHERE_DEFAULT_ZIGZAG_WIRING    0u
#define SPHERE_PEEK_COUNT               10u

/* =============================================================================
 * 2. 渲染节拍与交互规则默认常量 (1:1 对齐 Tools/sim_sphere.py)
 * ============================================================================= */
#define SPHERE_RENDER_DT_MS             20u    /* 50Hz 渲染帧间隔 (ms) */
#define SPHERE_PRESS_ACTIVE_TH          20u    /* 0.020 (20‰)，超过此值判定按下 */
#define SPHERE_RIPPLE_DELTA_TH          20u    /* 0.020 (20‰)，加压增量超过此值申请新涟漪 */
#define SPHERE_UNLOCK_REMAIN_PM         300u   /* 较深度基线减少 70% (剩 300‰) 解除单路锁定 */
#define SPHERE_RIPPLE_GUARD_MS          200u   /* 全局涟漪保护窗时长 (ms) */
#define SPHERE_RIPPLE_BOOST_NUM         3u     /* 保护窗内追加时旧涟漪衰减速率 × 3/2 (+50%) */
#define SPHERE_RIPPLE_BOOST_DEN         2u
#define SPHERE_RIPPLE_MAX_SLOTS         8u     /* 最大并发涟漪槽位数 */

/* 第 1 层：待机白呼吸 & 全局底色阻尼追随 */
#define SPHERE_STANDBY_PERIOD_MS        4000u  /* 默认待机白呼吸周期 (ms) */
#define SPHERE_STANDBY_BRI_MIN_PCT      15u    /* 默认待机最低亮度 (%) */
#define SPHERE_STANDBY_BRI_MAX_PCT      55u    /* 默认待机最高亮度 (%) */
#define SPHERE_BASE_FOLLOW_ALPHA_Q8     20u    /* 全局底色阻尼追随系数 (20/256 ≈ 7.8%/帧) */
#define SPHERE_BASE_BG_SCALE_MIN_PM     600u   /* 轻压背景亮度系数 (0.600) */
#define SPHERE_BASE_BG_SCALE_MAX_PM     780u   /* 满压背景亮度系数 (0.780) */
#define SPHERE_AFTERGLOW_BASE_MS        2000u  /* 松手余光基础时长 (ms) */
#define SPHERE_AFTERGLOW_EXTRA_MS       3000u  /* 满压叠加时长 (ms)，总计 2~5s */

/* 第 2 层：10 光区局部泛白 */
#define SPHERE_ZONE_WHITEN_COEFF_PM     3000u  /* 泛白倍率千分比 (3000=3.0x; 需求默认 0.8x=800) */
#define SPHERE_ZONE_WHITE_TARGET        240u   /* 局部泛白目标色值 (留 240->255 给纯白涟漪分层) */
#define SPHERE_ZONE_FOLLOW_ALPHA_Q8     64u    /* 局部泛白阻尼系数 (64/256 = 25%/帧) */

/* 第 3 层：球面涟漪动力学 (Q8 距离/速度与 Q16 寿命) */
#define SPHERE_RIPPLE_RADIUS_MIN        55u    /* 轻压目标扩散距离 (LUT 0~255) */
#define SPHERE_RIPPLE_RADIUS_MAX        255u   /* 满压扩散至球面正对侧 180° */
#define SPHERE_RIPPLE_SPEED_MIN_Q8      717u   /* 轻压波速 2.8 * 256 / 20ms */
#define SPHERE_RIPPLE_SPEED_MAX_Q8      1536u  /* 满压波速 6.0 * 256 / 20ms */
#define SPHERE_RIPPLE_WIDTH_MIN_Q8      (24u * 256u) /* 轻压波峰半宽 */
#define SPHERE_RIPPLE_WIDTH_MAX_Q8      (34u * 256u) /* 满压波峰半宽 */
#define SPHERE_RIPPLE_ENV_MIN_Q8        218u   /* 轻压初值 0.85 * 256 */
#define SPHERE_RIPPLE_ENV_MAX_Q8        256u   /* 满压初值 1.00 * 256 */
#define SPHERE_RIPPLE_FADE_TAIL_Q16     26214u /* 最后 40% 寿命 Smoothstep 缓出 (0.40 * 65536) */
#define SPHERE_RIPPLE_LIFE_EPS_Q16      328u   /* 寿命 <= 0.005 (328/65536) 回收槽位 */

/* 传统模式硬限制与按压打断策略 */
#define SPHERE_TRADITIONAL_MAX_DUR_S    1800u  /* 硬件写死最大持续时间上限: 30 分钟 */
#define SPHERE_PRESS_CANCELS_TRAD       1u     /* 1=按压打断传统模式后回默认白呼吸 */

/* =============================================================================
 * 3. 运行时在线调参结构体 (供 Keil Watch 与蓝牙 0x31 实时读写)
 * ============================================================================= */
typedef struct {
    uint16_t press_active_th;    /* 有效按下门限 (‰, 默认 20) */
    uint16_t ripple_delta_th;    /* 新涟漪触发增量 (‰, 默认 20) */
    uint16_t unlock_remain_pm;   /* 回退解锁剩余比例 (‰, 默认 300 = 减少 70%) */
    uint16_t ripple_guard_ms;    /* 全局涟漪保护时长 (ms, 默认 200) */
    uint16_t whiten_coeff_pm;    /* 局部泛白倍率 (‰, 默认 3000 = 3.0x) */
    uint16_t bg_scale_min_pm;    /* 轻压底色亮度系数 (‰, 默认 600) */
    uint16_t bg_scale_max_pm;    /* 满压底色亮度系数 (‰, 默认 780) */
    uint8_t  zone_white_target;  /* 局部泛白目标值 (默认 240) */
    uint8_t  base_follow_q8;     /* 全局底色阻尼追随系数 (Q8, 默认 20) */
    uint8_t  zone_follow_q8;     /* 局部泛白阻尼追随系数 (Q8, 默认 64) */
    uint8_t  enable_row_cap;     /* 1=开启 1~10 行绝对亮度硬上限(默认); 0=调试临时关闭 */
    uint8_t  output_mode;        /* 0=150全串, 1=10珠窥视窗, 2=10珠自动跟列 */
    uint8_t  zigzag_wiring;      /* 0=全列顺接, 1=奇偶列 Z 字蛇形折返 */
    uint8_t  press_cancels_trad; /* 1=按压取消临时传统模式; 0=余光后恢复 */
} APP_LightTuning_t;

/* =============================================================================
 * 4. 导出配置表与辅助函数
 * ============================================================================= */
extern const uint8_t     g_row_bri_limit[SPHERE_ROWS];       /* 1~10 行亮度硬上限 (0~255) */
extern uint8_t           g_peek_logic_idx[SPHERE_PEEK_COUNT];/* 10 珠窥视窗逻辑索引表 */
extern APP_LightTuning_t g_light_tuning;                     /* 在线可调交互参数 */

/**
 * @brief  初始化球面运行参数与 10 珠默认窥视索引表为出厂默认值
 * @param  无
 * @retval 无
 */
void APP_SphereCfg_Init(void);

/**
 * @brief  根据走线方向将逻辑编号 (col*10+row) 转换为物理串联灯珠编号
 * @param  logic_idx: 逻辑灯珠编号 (0 ~ 149)
 * @retval 物理灯珠序号 (0 ~ 149)
 */
uint16_t APP_SphereCfg_LogicToPhys(uint16_t logic_idx);

#ifdef __cplusplus
}
#endif

#endif /* __APP_SPHERE_CFG_H */
