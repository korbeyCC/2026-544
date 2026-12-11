/**
 * @file    app_sphere_cfg.c
 * @brief   2026-544 球面灯阵物理映射、行亮度硬上限与运行调参表实现
 */

#include "app_sphere_cfg.h"
#include "app_cfg.h"
#if PLUG_ENABLE_STORAGE
#include "app_Data.h"
#endif

/* =============================================================================
 * 1. 1~10 行绝对亮度硬上限表 (严格对应规格书 2.2 节: 90%, 100%, ..., 15%)
 * ============================================================================= */
const uint8_t g_row_bri_limit[SPHERE_ROWS] = {
    230u, /* Row 0 (第 1 行, 球顶):  90% */
    255u, /* Row 1 (第 2 行):       100% */
    255u, /* Row 2 (第 3 行):       100% */
    230u, /* Row 3 (第 4 行):        90% */
    217u, /* Row 4 (第 5 行, 赤道):  85% */
    179u, /* Row 5 (第 6 行):        70% */
    140u, /* Row 6 (第 7 行):        55% */
    102u, /* Row 7 (第 8 行):        40% */
     64u, /* Row 8 (第 9 行):        25% */
     38u  /* Row 9 (第 10 行, 球底): 15% */
};

/* 10 珠窥视窗口默认映射到第 0 列 (0,0) ~ (0,9)，可在 Keil Watch 改为任意 10 颗逻辑号 */
uint8_t g_peek_logic_idx[SPHERE_PEEK_COUNT] = {
    0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u
};

/* 全局运行时可调参数实例 */
APP_LightTuning_t g_light_tuning;

/**
 * @brief  初始化球面运行参数与 10 珠默认窥视索引表为出厂默认值
 * @param  无
 * @retval 无
 */
void APP_SphereCfg_Init(void)
{
    g_light_tuning.press_active_th    = SPHERE_PRESS_ACTIVE_TH;
    g_light_tuning.ripple_delta_th    = SPHERE_RIPPLE_DELTA_TH;
    g_light_tuning.unlock_remain_pm   = SPHERE_UNLOCK_REMAIN_PM;
    g_light_tuning.ripple_guard_ms    = SPHERE_RIPPLE_GUARD_MS;
    g_light_tuning.whiten_coeff_pm    = SPHERE_ZONE_WHITEN_COEFF_PM;
#if PLUG_ENABLE_STORAGE
    /* 从已装载的 Flash 持久化参数恢复 5 项压感交互调参 (对应协议 0x31) */
    g_light_tuning.press_active_th    = app_data.press_active_th;
    g_light_tuning.ripple_delta_th    = app_data.ripple_delta_th;
    g_light_tuning.unlock_remain_pm   = app_data.unlock_remain_pm;
    g_light_tuning.ripple_guard_ms    = app_data.ripple_guard_ms;
    g_light_tuning.whiten_coeff_pm    = app_data.whiten_coeff_pm;
#endif
    g_light_tuning.bg_scale_min_pm    = SPHERE_BASE_BG_SCALE_MIN_PM;
    g_light_tuning.bg_scale_max_pm    = SPHERE_BASE_BG_SCALE_MAX_PM;
    g_light_tuning.zone_white_target  = SPHERE_ZONE_WHITE_TARGET;
    g_light_tuning.base_follow_q8     = SPHERE_BASE_FOLLOW_ALPHA_Q8;
    g_light_tuning.zone_follow_q8     = SPHERE_ZONE_FOLLOW_ALPHA_Q8;
    g_light_tuning.enable_row_cap     = 1; /* 出厂默认开启行亮度上限保护电池与散热 */
    g_light_tuning.output_mode        = SPHERE_DEFAULT_OUTPUT_MODE;
    g_light_tuning.zigzag_wiring      = SPHERE_DEFAULT_ZIGZAG_WIRING;
    g_light_tuning.press_cancels_trad = SPHERE_PRESS_CANCELS_TRAD;

    for (uint8_t r = 0u; r < SPHERE_PEEK_COUNT; r++) {
        g_peek_logic_idx[r] = r; /* 默认第 0 列: logic_idx = 0..9 */
    }
}

/**
 * @brief  根据走线方向将逻辑编号 (col*10+row) 转换为物理串联灯珠编号
 * @param  logic_idx: 逻辑灯珠编号 (0 ~ 149)
 * @retval 物理串联灯珠序号 (0 ~ 149)
 */
uint16_t APP_SphereCfg_LogicToPhys(uint16_t logic_idx)
{
    if (logic_idx >= SPHERE_LEDS) {
        return 0u;
    }

    if (g_light_tuning.zigzag_wiring != 0u) {
        uint16_t col = logic_idx / SPHERE_ROWS;
        uint16_t row = logic_idx % SPHERE_ROWS;
        if ((g_light_tuning.zigzag_wiring == 2u) || ((col & 1u) != 0u)) {
            /* 2=全列底到顶顺接(每列均从底部0向上), 1=仅奇数列底到顶蛇形折返 */
            return (uint16_t)(col * SPHERE_ROWS + (SPHERE_ROWS - 1u - row));
        }
    }

    return logic_idx;
}
