/**
 * @file app_color_fx.c
 * @brief   2026 - 544 压感 HSL 色环映射、纯整型 Q8 / Q14 高精度插值与传统灯效生成器实现
 * @details 100 % 纯 32 位整型运算，零 math.h(sinf/cosf/powf) 依赖：
 * - 严格匹配《集成电路软件需求v2.txt》4.a 与 Tools / sim_sphere.py 的 pressureColor()；
 * - 升级为 65 点 Q14(0 ~16384) 余弦半周期表，彻底消除波峰 / 波谷量化平顶死区；
 * - 新增 APP_TradFx_StepQ8() 全程保留 Q8(0 ~65280) 亮度小数，配合 100Hz + 8 级抖动消除呼吸卡顿。
 */
#include "app_color_fx.h"
#include <string.h>

/* =============================================================================
 * 65 点 Q14 半周期余弦呼吸表: round(16384 * 0.5 * (1 - cos(pi * i / 64)))
 * i = 0 -> 0 (谷底), i = 64 -> 16384 (波峰)，对称展开成 128 步完整呼吸周期
 * 相比原 Q8 表精度提升 64 倍，低亮波谷段无重复台阶，仅占 130 字节 Flash
 * ============================================================================= */
static const uint16_t s_breath_half_lut_q14[65] = {
    0u, 10u, 39u, 89u, 157u, 246u, 353u, 479u, 624u, 787u, 967u,
    1165u, 1381u, 1612u, 1860u, 2122u, 2399u, 2691u, 2995u, 3312u, 3641u, 3980u,
    4330u, 4689u, 5057u, 5432u, 5814u, 6202u, 6594u, 6990u, 7389u, 7790u, 8192u,
    8594u, 8995u, 9394u, 9790u, 10182u, 10570u, 10952u, 11327u, 11695u, 12054u, 12404u,
    12743u, 13072u, 13389u, 13693u, 13985u, 14262u, 14524u, 14772u, 15003u, 15219u, 15417u,
    15597u, 15760u, 15905u, 16031u, 16138u, 16227u, 16295u, 16345u, 16374u, 16384u};

/* =============================================================================
 * 内部辅助函数 (全链路 Q8 / Q14 无损定点运算)
 * ============================================================================= */

/**
 * @brief   将 Q8 通道值四舍五入并钳位为 8 - bit 整数(0 ~255)
 * @param   v_q8: Q8 定点色值(0 ~65280)
 * @retval  8 - bit 色值(0 ~255)
 */
static uint8_t Color_Q8ToU8(int32_t v_q8)
{
    int32_t v = (v_q8 + 128) >> 8;
    if (v <= 0) {
        return 0u;
    }
    if (v >= 255) {
        return 255u;
    }
    return (uint8_t)v;
}

/**
 * @brief   将 8 - bit 原始 RGB 按「Q14 百分比亮度(0 ~100 << 14)」直接缩放到 Q8 颜色(0 ~65280)
 * @param   in: 原始 8 - bit RGB
 * @param   bri_pct_q14: 亮度百分比 Q14 定点(0 = 0 %, 1638400 = 100 %)
 * @param   out_r_q8: 输出 R(Q8)
 * @param   out_g_q8: 输出 G(Q8)
 * @param   out_b_q8: 输出 B(Q8)
 * @retval  无
 */
static void Color_ScalePctQ14_ToQ8(const APP_Rgb8_t *in, uint32_t bri_pct_q14, int32_t *out_r_q8,
                                   int32_t *out_g_q8, int32_t *out_b_q8)
{
    if (bri_pct_q14 > (100u << 14)) {
        bri_pct_q14 = (100u << 14);
    }

    /* 推导：out_q8 = in * (bri_pct_q14 / (100 * 16384)) * 256 = (in * bri_pct_q14) / 6400
       溢出校验：max = 255 * 1,638,400 = 417,792,000 < 4.29e9 (uint32_t 绝对安全) */
    *out_r_q8 = (int32_t)(((uint32_t)in->r * bri_pct_q14 + 3200u) / 6400u);
    *out_g_q8 = (int32_t)(((uint32_t)in->g * bri_pct_q14 + 3200u) / 6400u);
    *out_b_q8 = (int32_t)(((uint32_t)in->b * bri_pct_q14 + 3200u) / 6400u);
}

/**
 * @brief   对两个 Q8 颜色按精确时间比 num / den 执行 Q14 线性插值(无中间 8 - bit 截断)
 * @param   a_r / g / b: 起点 Q8 颜色 (0 ~ 65280)
 * @param   b_r / g / b: 终点 Q8 颜色 (0 ~ 65280)
 * @param   num: 已过时间 (ms)
 * @param   den: 总时长 (ms)
 * @param   out_r / g / b: 输出 Q8 颜色指针
 * @retval  无
 */
static void Color_LerpQ8_Ratio(int32_t a_r, int32_t a_g, int32_t a_b, int32_t b_r, int32_t b_g,
                               int32_t b_b, uint32_t num, uint32_t den, int32_t *out_r,
                               int32_t *out_g, int32_t *out_b)
{
    if (den == 0u || num >= den) {
        *out_r = b_r;
        *out_g = b_g;
        *out_b = b_b;
        return;
    }

    /* t_q14 ∈ [0, 16384]，max(num * 16384) = 65535 * 16384 = 1.07e9 < 4.29e9 */
    uint32_t t_q14   = (num * 16384u) / den;
    uint32_t inv_q14 = 16384u - t_q14;

    /* 无符号混合：max = 65280 * 16384 = 1.07e9 < 4.29e9，零符号位右移误差 */
    *out_r = (int32_t)(((uint32_t)a_r * inv_q14 + (uint32_t)b_r * t_q14 + 8192u) >> 14);
    *out_g = (int32_t)(((uint32_t)a_g * inv_q14 + (uint32_t)b_g * t_q14 + 8192u) >> 14);
    *out_b = (int32_t)(((uint32_t)a_b * inv_q14 + (uint32_t)b_b * t_q14 + 8192u) >> 14);
}

/**
 * @brief   查表并线性插值计算余弦呼吸相位 0.5 * (1 - cos(2piphase / period))，输出 Q14(0 ~16384)
 * @param   phase_ms: 当前周期内经过时间(ms)
 * @param   period_ms: 完整呼吸周期(ms)
 * @retval  呼吸强度相位(0 = 谷底, 16384 = 波峰)
 */
static uint16_t Color_BreathPhaseQ14(uint32_t phase_ms, uint16_t period_ms)
{
    if (period_ms == 0u) {
        return 16384u;
    }

    uint32_t p_mod = phase_ms % (uint32_t)period_ms;
    /* 映射至 [0, 128 * 256) 的 Q8 查表索引 (max: 30000 * 32768 = 9.83e8 < 4.29e9) */
    uint32_t pos_q8 = (p_mod * 128u * 256u) / (uint32_t)period_ms;
    uint32_t idx    = pos_q8 >> 8;    /* 0 ~ 127 */
    uint32_t frac   = pos_q8 & 0xFFu; /* 0 ~ 255 */

    uint16_t v0;
    uint16_t v1;
    if (idx < 64u) {
        v0 = s_breath_half_lut_q14[idx];
        v1 = s_breath_half_lut_q14[idx + 1u];
    } else {
        uint32_t ridx = 128u - idx; /* 64 -> 1 */
        v0            = s_breath_half_lut_q14[ridx];
        v1            = s_breath_half_lut_q14[ridx - 1u];
    }

    return (uint16_t)(((uint32_t)v0 * (256u - frac) + (uint32_t)v1 * frac + 128u) >> 8);
}

/**
 * @brief   将用户请求的传统模式持续时长(秒) 按硬件安全硬上限钳位为毫秒
 * @param   duration_s: 请求持续时间(秒，0 或 > 1800 均钳位为 1800)
 * @retval  钳位后的毫秒数
 */
static uint32_t TradFx_ClampDurationMs(uint16_t duration_s)
{
    if (duration_s == 0u || duration_s > SPHERE_TRADITIONAL_MAX_DUR_S) {
        duration_s = SPHERE_TRADITIONAL_MAX_DUR_S;
    }
    return (uint32_t)duration_s * 1000u;
}

/* =============================================================================
 * 核心色彩映射与呼吸相位 API
 * ============================================================================= */

/**
 * @brief   将归一化压力(0 ~1000) 映射为含背景亮度系数的底色 RGB
 * @param   p_permille: 归一化压力千分比(0 ~1000)
 * @param   bg_scale_min_q8: 轻压底色亮度系数(Q8, 默认 154 = 0.60)
 * @param   bg_scale_max_q8: 满压底色亮度系数(Q8, 默认 200 = 0.78)
 * @param   out: 输出 RGB 指针
 * @retval  无
 */
void APP_Color_PressureToBaseRgb(uint16_t p_permille, uint16_t bg_scale_min_q8,
                                 uint16_t bg_scale_max_q8, APP_Rgb8_t *out)
{
    if (out == NULL) {
        return;
    }

    if (bg_scale_min_q8 > 256u) {
        bg_scale_min_q8 = 256u;
    }
    if (bg_scale_max_q8 > 256u) {
        bg_scale_max_q8 = 256u;
    }

    uint32_t p    = (p_permille > 1000u) ? 1000u : (uint32_t)p_permille;
    uint32_t p_sq = (p * p + 500u) / 1000u;
    uint32_t pc   = ((100u - SPHERE_COLOR_CURVE_QUAD_PCT) * p +
                     SPHERE_COLOR_CURVE_QUAD_PCT * p_sq + 50u) / 100u;
    uint32_t r    = 0u;
    uint32_t g    = 0u;
    uint32_t b    = 0u;

    if (pc <= 100u) {
        /* t ∈ [0.00, 0.10]: 严格等价 hslToRgb(60°, s=rise, l=1-0.5*rise) */
        uint32_t rise_pm = pc * 10u; /* 0 ~ 1000 */
        uint32_t c_pm    = (rise_pm * rise_pm + 500u) / 1000u;
        uint32_t rg_pm   = 1000u - (rise_pm / 2u) + (c_pm / 2u);
        uint32_t b_pm    = 1000u - (rise_pm / 2u) - (c_pm / 2u);
        r                = (rg_pm * 255u + 500u) / 1000u;
        g                = r;
        b                = (b_pm * 255u + 500u) / 1000u;
    } else {
        /* t ∈ (0.10, 1.00]: s=1, l=0.5, hue 从 60° 线性扫至 360°，5 段各宽 180‰ */
        uint32_t dp = pc - 100u; /* 1 ~ 900 */
        if (dp < 180u) {
            r = ((180u - dp) * 255u + 90u) / 180u;
            g = 255u;
            b = 0u;
        } else if (dp < 360u) {
            r = 0u;
            g = 255u;
            b = ((dp - 180u) * 255u + 90u) / 180u;
        } else if (dp < 540u) {
            r = 0u;
            g = ((540u - dp) * 255u + 90u) / 180u;
            b = 255u;
        } else if (dp < 720u) {
            r = ((dp - 540u) * 255u + 90u) / 180u;
            g = 0u;
            b = 255u;
        } else {
            r = 255u;
            g = 0u;
            b = ((900u - dp) * 255u + 90u) / 180u;
        }
    }

    uint32_t scale_q8;
    if (bg_scale_max_q8 >= bg_scale_min_q8) {
        scale_q8 = (uint32_t)bg_scale_min_q8 +
                   (((uint32_t)(bg_scale_max_q8 - bg_scale_min_q8) * p + 500u) / 1000u);
    } else {
        scale_q8 = (uint32_t)bg_scale_min_q8 -
                   (((uint32_t)(bg_scale_min_q8 - bg_scale_max_q8) * p + 500u) / 1000u);
    }

    out->r = (uint8_t)((r * scale_q8 + 128u) >> 8);
    out->g = (uint8_t)((g * scale_q8 + 128u) >> 8);
    out->b = (uint8_t)((b * scale_q8 + 128u) >> 8);
}

/**
 * @brief   8 - bit RGB 线性插值(纯整型 Q8 进度 0 ~256)
 * @param   a: 起点色指针
 * @param   b: 终点色指针
 * @param   t_q8: 归一化进度(0 = 全 a, 256 = 全 b)
 * @param   out: 输出插值色指针
 * @retval  无
 */
void APP_Color_LerpRgb8(const APP_Rgb8_t *a, const APP_Rgb8_t *b, uint16_t t_q8, APP_Rgb8_t *out)
{
    if (a == NULL || b == NULL || out == NULL) {
        return;
    }
    if (t_q8 >= 256u) {
        *out = *b;
        return;
    }
    uint32_t inv = 256u - (uint32_t)t_q8;
    out->r       = (uint8_t)(((uint32_t)a->r * inv + (uint32_t)b->r * (uint32_t)t_q8 + 128u) >> 8);
    out->g       = (uint8_t)(((uint32_t)a->g * inv + (uint32_t)b->g * (uint32_t)t_q8 + 128u) >> 8);
    out->b       = (uint8_t)(((uint32_t)a->b * inv + (uint32_t)b->b * (uint32_t)t_q8 + 128u) >> 8);
}

/**
 * @brief   查表计算余弦呼吸相位 0.5 * (1 - cos(2piphase / period))，输出 Q8(0 ~256)
 * @note    保留原接口完全兼容旧调用，内部复用 Q14 高精度查表
 * @param   phase_ms: 当前周期内经过时间(ms)
 * @param   period_ms: 完整呼吸周期(ms)
 * @retval  呼吸强度相位(0 = 谷底, 256 = 波峰)
 */
uint16_t APP_Color_BreathPhaseQ8(uint32_t phase_ms, uint16_t period_ms)
{
    uint16_t ph_q14 = Color_BreathPhaseQ14(phase_ms, period_ms);
    return (uint16_t)((ph_q14 + 32u) >> 6);
}

/* =============================================================================
 * 传统灯效生成器实现 (规格书第 4 章 0x00 ~ 0x03)
 * ============================================================================= */

/**
 * @brief   将传统灯效器复位为默认 0x11 白色呼吸待机 (受 SPHERE_TRADITIONAL_MAX_DUR_S 限时，到期后熄灯)
 * @param   fx: 传统灯效上下文指针
 * @retval  无
 */
void APP_TradFx_SetDefaultBreath(APP_TradFx_t *fx)
{
    if (fx == NULL) {
        return;
    }
    APP_Rgb8_t prev  = fx->last_out_rgb;
    APP_Rgb8_t white = {255u, 255u, 255u};
    memset(fx, 0, sizeof(*fx));
    fx->last_out_rgb = prev;
    APP_TradFx_SetBreath(fx, white, SPHERE_STANDBY_BRI_MIN_PCT, SPHERE_STANDBY_BRI_MAX_PCT,
                         SPHERE_STANDBY_PERIOD_MS, SPHERE_TRADITIONAL_MAX_DUR_S);
    fx->is_default_standby = true;
}

/**
 * @brief   设置为熄灯待机模式(0x00)
 * @param   fx: 传统灯效上下文指针
 * @param   fade_ms: 渐变熄灭时长(ms)
 * @retval  无
 */
void APP_TradFx_SetOff(APP_TradFx_t *fx, uint16_t fade_ms)
{
    if (fx == NULL) {
        return;
    }
    fx->mode               = (uint8_t)APP_TRAD_MODE_OFF;
    fx->is_default_standby = true;
    fx->remain_ms          = 0u;
    fx->fade_start_rgb     = fx->last_out_rgb;
    fx->fade_ms            = (fade_ms < 20u) ? 20u : fade_ms;
    fx->fade_elapsed_ms    = 0u;
}

/**
 * @brief   设置为单色常亮模式(0x01，持续时间自动钳位至 1800s)
 * @param   fx: 传统灯效上下文指针
 * @param   color: 目标色 RGB
 * @param   bri_pct: 亮度(0 ~100)
 * @param   duration_s: 持续时长(秒)
 * @param   fade_ms: 平滑过渡时长(ms)
 * @retval  无
 */
void APP_TradFx_SetSolid(APP_TradFx_t *fx, APP_Rgb8_t color, uint8_t bri_pct, uint16_t duration_s,
                         uint16_t fade_ms)
{
    if (fx == NULL) {
        return;
    }
    fx->mode               = (uint8_t)APP_TRAD_MODE_SOLID;
    fx->is_default_standby = false;
    fx->color_count        = 1u;
    fx->colors[0]          = color;
    fx->bri_max_pct        = (bri_pct > 100u) ? 100u : bri_pct;
    fx->remain_ms          = TradFx_ClampDurationMs(duration_s);
    fx->fade_start_rgb     = fx->last_out_rgb;
    fx->fade_ms            = (fade_ms < 20u) ? 20u : fade_ms;
    fx->fade_elapsed_ms    = 0u;
}

/**
 * @brief   设置为单色呼吸模式(0x02，持续时间自动钳位至 1800s)
 * @param   fx: 传统灯效上下文指针
 * @param   color: 目标色 RGB
 * @param   bri_min_pct: 最低亮度(0 ~100)
 * @param   bri_max_pct: 最高亮度(0 ~100)
 * @param   period_ms: 周期(500 ~20000 ms)
 * @param   duration_s: 持续时长(秒)
 * @retval  无
 */
void APP_TradFx_SetBreath(APP_TradFx_t *fx, APP_Rgb8_t color, uint8_t bri_min_pct,
                          uint8_t bri_max_pct, uint16_t period_ms, uint16_t duration_s)
{
    if (fx == NULL) {
        return;
    }
    if (bri_min_pct > 100u)
        bri_min_pct = 100u;
    if (bri_max_pct > 100u)
        bri_max_pct = 100u;
    if (bri_min_pct > bri_max_pct) {
        uint8_t tmp = bri_min_pct;
        bri_min_pct = bri_max_pct;
        bri_max_pct = tmp;
    }
    if (period_ms < 500u)
        period_ms = 500u;
    if (period_ms > 20000u)
        period_ms = 20000u;

    fx->mode               = (uint8_t)APP_TRAD_MODE_BREATH;
    fx->is_default_standby = false;
    fx->color_count        = 1u;
    fx->colors[0]          = color;
    fx->bri_min_pct        = bri_min_pct;
    fx->bri_max_pct        = bri_max_pct;
    fx->period_ms          = period_ms;
    fx->phase_ms           = 0u;
    fx->remain_ms          = TradFx_ClampDurationMs(duration_s);
}

/**
 * @brief   设置为多色变幻模式(0x03，2 ~16 色)
 * @param   fx: 传统灯效上下文指针
 * @param   colors: 颜色数组指针
 * @param   count: 颜色个数(2 ~16)
 * @param   sub_mode: 子模式(0 = 150ms快切, 1 = 无极过渡, 2 = 呼吸谷底换色)
 * @param   bri_pct: 整体亮度(0 ~100)
 * @param   step_ms: 单色周期(200 ~30000 ms)
 * @param   duration_s: 持续时长(秒)
 * @retval  true - 成功; false - 参数非法
 */
bool APP_TradFx_SetMultiColor(APP_TradFx_t *fx, const APP_Rgb8_t *colors, uint8_t count,
                              uint8_t sub_mode, uint8_t bri_pct, uint16_t step_ms,
                              uint16_t duration_s)
{
    if (fx == NULL || colors == NULL || count < 2u || count > APP_TRAD_MAX_COLORS ||
        sub_mode > 2u) {
        return false;
    }
    if (step_ms < 200u)
        step_ms = 200u;
    if (step_ms > 30000u)
        step_ms = 30000u;

    fx->mode               = (uint8_t)APP_TRAD_MODE_MULTICOLOR;
    fx->sub_mode           = sub_mode;
    fx->is_default_standby = false;
    fx->color_count        = count;
    memcpy(fx->colors, colors, (size_t)count * sizeof(APP_Rgb8_t));
    fx->bri_min_pct   = 0u;
    fx->bri_max_pct   = (bri_pct > 100u) ? 100u : bri_pct;
    fx->period_ms     = step_ms;
    fx->phase_ms      = 0u;
    fx->cur_color_idx = 0u;
    fx->remain_ms     = TradFx_ClampDurationMs(duration_s);
    return true;
}

/**
 * @brief   高精度 Q8 版传统灯效步进：消除 uint8_t 百分比中间截断，直接输出 Q8 RGB(0 ~65280)
 * @param   fx: 传统灯效上下文指针
 * @param   dt_ms: 帧间隔(ms，如 10ms = 100Hz)
 * @param   out_r_q8: 输出 R(Q8)
 * @param   out_g_q8: 输出 G(Q8)
 * @param   out_b_q8: 输出 B(Q8)
 * @retval  无
 */
void APP_TradFx_StepQ8(APP_TradFx_t *fx, uint16_t dt_ms, int32_t *out_r_q8, int32_t *out_g_q8,
                       int32_t *out_b_q8)
{
    if (fx == NULL || out_r_q8 == NULL || out_g_q8 == NULL || out_b_q8 == NULL) {
        return;
    }

    /* 1. 全部非熄灯传统模式均受硬件最大持续时间倒计时控制：
     *    临时传统模式到期 -> 回默认 0x11 白呼吸；默认白呼吸到期 -> 平滑熄灯待机 */
    if (fx->mode != (uint8_t)APP_TRAD_MODE_OFF) {
        if (fx->remain_ms > (uint32_t)dt_ms) {
            fx->remain_ms -= (uint32_t)dt_ms;
        } else if (!fx->is_default_standby) {
            APP_TradFx_SetDefaultBreath(fx);
        } else {
            APP_TradFx_SetOff(fx, 1000u);
        }
    }

    int32_t r_q8 = 0;
    int32_t g_q8 = 0;
    int32_t b_q8 = 0;

    /* 2. 按模式在 Q8 / Q14 空间计算本帧精确颜色 (零 8-bit 截断台阶) */
    switch (fx->mode) {
        case APP_TRAD_MODE_OFF: {
            if (fx->fade_elapsed_ms < fx->fade_ms) {
                fx->fade_elapsed_ms = (uint16_t)(fx->fade_elapsed_ms + dt_ms);
                if (fx->fade_elapsed_ms > fx->fade_ms) {
                    fx->fade_elapsed_ms = fx->fade_ms;
                }
            }
            Color_LerpQ8_Ratio((int32_t)fx->fade_start_rgb.r << 8, (int32_t)fx->fade_start_rgb.g << 8,
                               (int32_t)fx->fade_start_rgb.b << 8, 0, 0, 0, fx->fade_elapsed_ms,
                               fx->fade_ms, &r_q8, &g_q8, &b_q8);
            break;
        }

        case APP_TRAD_MODE_SOLID: {
            int32_t tgt_r, tgt_g, tgt_b;
            Color_ScalePctQ14_ToQ8(&fx->colors[0], (uint32_t)fx->bri_max_pct << 14, &tgt_r, &tgt_g,
                                   &tgt_b);
            if (fx->fade_elapsed_ms < fx->fade_ms) {
                fx->fade_elapsed_ms = (uint16_t)(fx->fade_elapsed_ms + dt_ms);
                if (fx->fade_elapsed_ms > fx->fade_ms) {
                    fx->fade_elapsed_ms = fx->fade_ms;
                }
            }
            Color_LerpQ8_Ratio((int32_t)fx->fade_start_rgb.r << 8, (int32_t)fx->fade_start_rgb.g << 8,
                               (int32_t)fx->fade_start_rgb.b << 8, tgt_r, tgt_g, tgt_b,
                               fx->fade_elapsed_ms, fx->fade_ms, &r_q8, &g_q8, &b_q8);
            break;
        }

        case APP_TRAD_MODE_BREATH: {
            fx->phase_ms         = (fx->phase_ms + (uint32_t)dt_ms) % (uint32_t)fx->period_ms;
            uint16_t ph_q14      = Color_BreathPhaseQ14(fx->phase_ms, fx->period_ms);
            uint32_t bri_pct_q14 = ((uint32_t)fx->bri_min_pct << 14) +
                                   (uint32_t)(fx->bri_max_pct - fx->bri_min_pct) * (uint32_t)ph_q14;
            Color_ScalePctQ14_ToQ8(&fx->colors[0], bri_pct_q14, &r_q8, &g_q8, &b_q8);
            break;
        }

        case APP_TRAD_MODE_MULTICOLOR: {
            uint8_t next_idx = (uint8_t)((fx->cur_color_idx + 1u) % fx->color_count);
            fx->phase_ms += (uint32_t)dt_ms;
            if (fx->phase_ms >= (uint32_t)fx->period_ms) {
                fx->phase_ms %= (uint32_t)fx->period_ms;
                fx->cur_color_idx = next_idx;
                next_idx          = (uint8_t)((fx->cur_color_idx + 1u) % fx->color_count);
            }

            if (fx->sub_mode == (uint8_t)APP_TRAD_MULTI_FAST_CUT) {
                /* 周期前 150ms 从上一色平滑 lerp 到当前色，其余时间稳态保持 */
                uint8_t prev_idx =
                    (uint8_t)((fx->cur_color_idx + fx->color_count - 1u) % fx->color_count);
                int32_t pr, pg, pb, cr, cg, cb;
                uint32_t bri_q14 = (uint32_t)fx->bri_max_pct << 14;
                Color_ScalePctQ14_ToQ8(&fx->colors[prev_idx], bri_q14, &pr, &pg, &pb);
                Color_ScalePctQ14_ToQ8(&fx->colors[fx->cur_color_idx], bri_q14, &cr, &cg, &cb);
                uint16_t cut_ms = (fx->period_ms < 150u) ? fx->period_ms : 150u;
                Color_LerpQ8_Ratio(pr, pg, pb, cr, cg, cb, fx->phase_ms, cut_ms, &r_q8, &g_q8, &b_q8);
            } else if (fx->sub_mode == (uint8_t)APP_TRAD_MULTI_SMOOTH) {
                /* 全周期无极自然过渡至下一色 */
                int32_t cr, cg, cb, nr, ng, nb;
                uint32_t bri_q14 = (uint32_t)fx->bri_max_pct << 14;
                Color_ScalePctQ14_ToQ8(&fx->colors[fx->cur_color_idx], bri_q14, &cr, &cg, &cb);
                Color_ScalePctQ14_ToQ8(&fx->colors[next_idx], bri_q14, &nr, &ng, &nb);
                Color_LerpQ8_Ratio(cr, cg, cb, nr, ng, nb, fx->phase_ms, fx->period_ms, &r_q8, &g_q8,
                                   &b_q8);
            } else {
                /* 呼吸式无极过渡：单色在完整周期内从 0 亮到峰再暗到 0，在谷底无感换色 */
                uint16_t ph_q14      = Color_BreathPhaseQ14(fx->phase_ms, fx->period_ms);
                uint32_t bri_pct_q14 = (uint32_t)fx->bri_max_pct * (uint32_t)ph_q14;
                Color_ScalePctQ14_ToQ8(&fx->colors[fx->cur_color_idx], bri_pct_q14, &r_q8, &g_q8,
                                       &b_q8);
            }
            break;
        }

        default:
            APP_TradFx_SetDefaultBreath(fx);
            break;
    }

    fx->last_out_rgb.r = Color_Q8ToU8(r_q8);
    fx->last_out_rgb.g = Color_Q8ToU8(g_q8);
    fx->last_out_rgb.b = Color_Q8ToU8(b_q8);

    *out_r_q8 = r_q8;
    *out_g_q8 = g_q8;
    *out_b_q8 = b_q8;
}

/**
 * @brief   每帧推进传统灯效生成器并输出此刻实时待机 8 - bit RGB(兼容旧接口)
 * @param   fx: 传统灯效上下文指针
 * @param   dt_ms: 帧间隔(ms)
 * @param   out: 输出此刻 RGB 指针
 * @retval  无
 */
void APP_TradFx_Step(APP_TradFx_t *fx, uint16_t dt_ms, APP_Rgb8_t *out)
{
    if (fx == NULL || out == NULL) {
        return;
    }

    int32_t r_q8 = 0;
    int32_t g_q8 = 0;
    int32_t b_q8 = 0;
    APP_TradFx_StepQ8(fx, dt_ms, &r_q8, &g_q8, &b_q8);

    out->r = fx->last_out_rgb.r;
    out->g = fx->last_out_rgb.g;
    out->b = fx->last_out_rgb.b;
}
