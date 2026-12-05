/**
 * @file    app_color_fx.c
 * @brief   2026-544 压感 HSL 色环映射、纯整型插值与传统灯效生成器实现
 * @details 100% 纯 32 位整型运算，零 math.h (sinf/cosf/powf) 依赖：
 *          - 严格匹配《集成电路软件需求v2.txt》4.a 与 Tools/sim_sphere.py 的 pressureColor()；
 *          - 内置 65 点余弦半周期表 (0.5*(1-cos(pi*i/64))) 实现平滑呼吸曲线。
 */

#include "app_color_fx.h"
#include <string.h>

/* =============================================================================
 * 1. 65 点半周期余弦呼吸表: round(256 * 0.5 * (1 - cos(pi * i / 64)))
 *    i = 0 -> 0 (谷底), i = 64 -> 256 (波峰)，对称展开成 128 步完整呼吸周期
 * ============================================================================= */
static const uint16_t s_breath_half_lut[65] = {
      0u,   0u,   1u,   1u,   2u,   4u,   5u,   7u,
     10u,  12u,  15u,  18u,  22u,  25u,  29u,  34u,
     38u,  42u,  47u,  52u,  57u,  63u,  68u,  74u,
     79u,  85u,  91u,  97u, 103u, 109u, 115u, 122u,
    128u, 134u, 141u, 147u, 153u, 159u, 165u, 171u,
    177u, 182u, 188u, 193u, 199u, 204u, 209u, 214u,
    218u, 222u, 227u, 231u, 234u, 238u, 241u, 244u,
    246u, 249u, 251u, 252u, 254u, 255u, 255u, 256u,
    256u
};

/* =============================================================================
 * 2. 内部辅助函数
 * ============================================================================= */

/**
 * @brief  将颜色按百分比亮度 (0 ~ 100) 缩放
 * @param  in     : 原始颜色
 * @param  bri_pct: 亮度百分比 (0 ~ 100)
 * @param  out    : 输出缩放后颜色
 * @retval 无
 */
static void Color_ScalePct(const APP_Rgb8_t *in, uint8_t bri_pct, APP_Rgb8_t *out)
{
    uint16_t b = (bri_pct > 100u) ? 100u : (uint16_t)bri_pct;
    out->r = (uint8_t)(((uint16_t)in->r * b + 50u) / 100u);
    out->g = (uint8_t)(((uint16_t)in->g * b + 50u) / 100u);
    out->b = (uint8_t)(((uint16_t)in->b * b + 50u) / 100u);
}

/**
 * @brief  将用户请求的传统模式持续时长 (秒) 按硬件安全硬上限钳位为毫秒
 * @param  duration_s: 请求持续时间 (秒，0 或 >1800 均钳位为 1800)
 * @retval 钳位后的毫秒数
 */
static uint32_t TradFx_ClampDurationMs(uint16_t duration_s)
{
    if (duration_s == 0u || duration_s > SPHERE_TRADITIONAL_MAX_DUR_S) {
        duration_s = SPHERE_TRADITIONAL_MAX_DUR_S;
    }
    return (uint32_t)duration_s * 1000u;
}

/* =============================================================================
 * 3. 核心色彩映射与呼吸相位 API
 * ============================================================================= */

/**
 * @brief  将归一化压力 (0~1000) 严格按需求 4.a HSL 色环映射为含背景亮度系数的底色 RGB
 * @param  p_permille     : 归一化压力千分比 (0 ~ 1000)
 * @param  bg_scale_min_q8: 轻压底色亮度系数 (Q8, 默认 154 = 0.60)
 * @param  bg_scale_max_q8: 满压底色亮度系数 (Q8, 默认 200 = 0.78)
 * @param  out            : 输出 RGB 指针
 * @retval 无
 */
void APP_Color_PressureToBaseRgb(uint16_t p_permille,
                                 uint16_t bg_scale_min_q8,
                                 uint16_t bg_scale_max_q8,
                                 APP_Rgb8_t *out)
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

    uint32_t p = (p_permille > 1000u) ? 1000u : (uint32_t)p_permille;
    uint32_t r = 0u;
    uint32_t g = 0u;
    uint32_t b = 0u;

    if (p <= 100u) {
        /* t ∈ [0.00, 0.10]: 严格等价 hslToRgb(60°, s=rise, l=1-0.5*rise)
         * 代数化简: c = rise^2, m = 1 - 0.5*rise - 0.5*rise^2,
         * R = G = c + m = 1 - 0.5*rise + 0.5*rise^2, B = m */
        uint32_t rise_pm = p * 10u;                          /* 0 ~ 1000 */
        uint32_t c_pm    = (rise_pm * rise_pm + 500u) / 1000u;
        uint32_t rg_pm   = 1000u - (rise_pm / 2u) + (c_pm / 2u);
        uint32_t b_pm    = 1000u - (rise_pm / 2u) - (c_pm / 2u);
        r = (rg_pm * 255u + 500u) / 1000u;
        g = r;
        b = (b_pm * 255u + 500u) / 1000u;
    } else {
        /* t ∈ (0.10, 1.00]: s=1, l=0.5, hue 从 60° 线性扫至 360°，5 段各宽 180‰ */
        uint32_t dp = p - 100u; /* 1 ~ 900 */
        if (dp < 180u) {
            /* 60° -> 120°: 黄(255,255,0) -> 绿(0,255,0) */
            r = ((180u - dp) * 255u + 90u) / 180u;
            g = 255u;
            b = 0u;
        } else if (dp < 360u) {
            /* 120° -> 180°: 绿(0,255,0) -> 青(0,255,255) */
            r = 0u;
            g = 255u;
            b = ((dp - 180u) * 255u + 90u) / 180u;
        } else if (dp < 540u) {
            /* 180° -> 240°: 青(0,255,255) -> 蓝(0,0,255) */
            r = 0u;
            g = ((540u - dp) * 255u + 90u) / 180u;
            b = 255u;
        } else if (dp < 720u) {
            /* 240° -> 300°: 蓝(0,0,255) -> 紫(255,0,255) */
            r = ((dp - 540u) * 255u + 90u) / 180u;
            g = 0u;
            b = 255u;
        } else {
            /* 300° -> 360°: 紫(255,0,255) -> 红(255,0,0) */
            r = 255u;
            g = 0u;
            b = ((900u - dp) * 255u + 90u) / 180u;
        }
    }

    /* 乘背景亮度系数 (0.60 ~ 0.78 随压力递增，为 100% 白色涟漪保留对比层次) */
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
 * @brief  8-bit RGB 线性插值 (纯整型 Q8 进度 0~256)
 * @param  a   : 起点色指针
 * @param  b   : 终点色指针
 * @param  t_q8: 归一化进度 (0 = 全 a, 256 = 全 b)
 * @param  out : 输出插值色指针
 * @retval 无
 */
void APP_Color_LerpRgb8(const APP_Rgb8_t *a, const APP_Rgb8_t *b,
                        uint16_t t_q8, APP_Rgb8_t *out)
{
    if (a == NULL || b == NULL || out == NULL) {
        return;
    }
    if (t_q8 >= 256u) {
        *out = *b;
        return;
    }
    uint32_t inv = 256u - (uint32_t)t_q8;
    out->r = (uint8_t)(((uint32_t)a->r * inv + (uint32_t)b->r * (uint32_t)t_q8 + 128u) >> 8);
    out->g = (uint8_t)(((uint32_t)a->g * inv + (uint32_t)b->g * (uint32_t)t_q8 + 128u) >> 8);
    out->b = (uint8_t)(((uint32_t)a->b * inv + (uint32_t)b->b * (uint32_t)t_q8 + 128u) >> 8);
}

/**
 * @brief  查表计算余弦呼吸相位 0.5 * (1 - cos(2*pi*phase/period))，输出 Q8 (0 ~ 256)
 * @param  phase_ms : 当前周期内经过时间 (ms)
 * @param  period_ms: 完整呼吸周期 (ms)
 * @retval 呼吸强度相位 (0 = 谷底, 256 = 波峰)
 */
uint16_t APP_Color_BreathPhaseQ8(uint32_t phase_ms, uint16_t period_ms)
{
    if (period_ms == 0u) {
        return 256u;
    }
    uint32_t p_mod = phase_ms % (uint32_t)period_ms;
    /* 映射至 [0, 128 * 256) 的 Q8 查表索引 */
    uint32_t pos_q8 = (p_mod * 128u * 256u) / (uint32_t)period_ms;
    uint32_t idx    = pos_q8 >> 8;       /* 0 ~ 127 */
    uint32_t frac   = pos_q8 & 0xFFu;    /* 0 ~ 255 */

    uint16_t v0;
    uint16_t v1;
    if (idx < 64u) {
        v0 = s_breath_half_lut[idx];
        v1 = s_breath_half_lut[idx + 1u];
    } else {
        uint32_t ridx = 128u - idx;      /* 64 -> 1 */
        v0 = s_breath_half_lut[ridx];
        v1 = s_breath_half_lut[ridx - 1u];
    }
    return (uint16_t)(((uint32_t)v0 * (256u - frac) + (uint32_t)v1 * frac + 128u) >> 8);
}

/* =============================================================================
 * 4. 传统灯效生成器实现 (规格书第 4 章 0x00 ~ 0x03)
 * ============================================================================= */

/**
 * @brief  将传统灯效器复位为默认 4s 白色呼吸待机 (15% ~ 55% 无限循环)
 * @param  fx: 传统灯效上下文指针
 * @retval 无
 */
void APP_TradFx_SetDefaultBreath(APP_TradFx_t *fx)
{
    if (fx == NULL) {
        return;
    }
    APP_Rgb8_t prev = fx->last_out_rgb;
    memset(fx, 0, sizeof(*fx));
    fx->mode               = (uint8_t)APP_TRAD_MODE_BREATH;
    fx->is_default_standby = true;
    fx->color_count        = 1u;
    fx->colors[0].r        = 255u;
    fx->colors[0].g        = 255u;
    fx->colors[0].b        = 255u;
    fx->bri_min_pct        = SPHERE_STANDBY_BRI_MIN_PCT;
    fx->bri_max_pct        = SPHERE_STANDBY_BRI_MAX_PCT;
    fx->period_ms          = SPHERE_STANDBY_PERIOD_MS;
    fx->last_out_rgb       = prev;
}

/**
 * @brief  设置为熄灯待机模式 (0x00)
 * @param  fx     : 传统灯效上下文指针
 * @param  fade_ms: 渐变熄灭时长 (ms)
 * @retval 无
 */
void APP_TradFx_SetOff(APP_TradFx_t *fx, uint16_t fade_ms)
{
    if (fx == NULL) {
        return;
    }
    fx->mode               = (uint8_t)APP_TRAD_MODE_OFF;
    fx->is_default_standby = true; /* 熄灯待机不限时，可随时被按压唤醒 */
    fx->remain_ms          = 0u;
    fx->fade_start_rgb     = fx->last_out_rgb;
    fx->fade_ms            = (fade_ms < 20u) ? 20u : fade_ms;
    fx->fade_elapsed_ms    = 0u;
}

/**
 * @brief  设置为单色常亮模式 (0x01，持续时间自动钳位至 1800s)
 * @param  fx        : 传统灯效上下文指针
 * @param  color     : 目标色 RGB
 * @param  bri_pct   : 亮度 (0 ~ 100)
 * @param  duration_s: 持续时长 (秒)
 * @param  fade_ms   : 平滑过渡时长 (ms)
 * @retval 无
 */
void APP_TradFx_SetSolid(APP_TradFx_t *fx, APP_Rgb8_t color, uint8_t bri_pct,
                         uint16_t duration_s, uint16_t fade_ms)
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
 * @brief  设置为单色呼吸模式 (0x02，持续时间自动钳位至 1800s)
 * @param  fx         : 传统灯效上下文指针
 * @param  color      : 目标色 RGB
 * @param  bri_min_pct: 最低亮度 (0 ~ 100)
 * @param  bri_max_pct: 最高亮度 (0 ~ 100)
 * @param  period_ms  : 周期 (500 ~ 20000 ms)
 * @param  duration_s : 持续时长 (秒)
 * @retval 无
 */
void APP_TradFx_SetBreath(APP_TradFx_t *fx, APP_Rgb8_t color,
                          uint8_t bri_min_pct, uint8_t bri_max_pct,
                          uint16_t period_ms, uint16_t duration_s)
{
    if (fx == NULL) {
        return;
    }
    if (bri_min_pct > 100u) bri_min_pct = 100u;
    if (bri_max_pct > 100u) bri_max_pct = 100u;
    if (bri_min_pct > bri_max_pct) {
        uint8_t tmp = bri_min_pct;
        bri_min_pct = bri_max_pct;
        bri_max_pct = tmp;
    }
    if (period_ms < 500u)   period_ms = 500u;
    if (period_ms > 20000u) period_ms = 20000u;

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
 * @brief  设置为多色变幻模式 (0x03，2~16 色)
 * @param  fx        : 传统灯效上下文指针
 * @param  colors    : 颜色数组指针
 * @param  count     : 颜色个数 (2 ~ 16)
 * @param  sub_mode  : 子模式 (0=150ms快切, 1=无极过渡, 2=呼吸谷底换色)
 * @param  bri_pct   : 整体亮度 (0 ~ 100)
 * @param  step_ms   : 单色周期 (200 ~ 30000 ms)
 * @param  duration_s: 持续时长 (秒)
 * @retval true-成功; false-参数非法
 */
bool APP_TradFx_SetMultiColor(APP_TradFx_t *fx, const APP_Rgb8_t *colors, uint8_t count,
                              uint8_t sub_mode, uint8_t bri_pct,
                              uint16_t step_ms, uint16_t duration_s)
{
    if (fx == NULL || colors == NULL || count < 2u || count > APP_TRAD_MAX_COLORS || sub_mode > 2u) {
        return false;
    }
    if (step_ms < 200u)   step_ms = 200u;
    if (step_ms > 30000u) step_ms = 30000u;

    fx->mode               = (uint8_t)APP_TRAD_MODE_MULTICOLOR;
    fx->sub_mode           = sub_mode;
    fx->is_default_standby = false;
    fx->color_count        = count;
    memcpy(fx->colors, colors, (size_t)count * sizeof(APP_Rgb8_t));
    fx->bri_min_pct        = 0u;
    fx->bri_max_pct        = (bri_pct > 100u) ? 100u : bri_pct;
    fx->period_ms          = step_ms;
    fx->phase_ms           = 0u;
    fx->cur_color_idx      = 0u;
    fx->remain_ms          = TradFx_ClampDurationMs(duration_s);
    return true;
}

/**
 * @brief  每帧推进传统灯效生成器并输出此刻实时待机 RGB
 * @param  fx   : 传统灯效上下文指针
 * @param  dt_ms: 帧间隔 (ms)
 * @param  out  : 输出此刻 RGB 指针
 * @retval 无
 */
void APP_TradFx_Step(APP_TradFx_t *fx, uint16_t dt_ms, APP_Rgb8_t *out)
{
    if (fx == NULL || out == NULL) {
        return;
    }

    /* 1. 非默认待机的临时传统模式走硬件持续时间倒计时，到期自动回落默认白呼吸 */
    if (!fx->is_default_standby) {
        if (fx->remain_ms > (uint32_t)dt_ms) {
            fx->remain_ms -= (uint32_t)dt_ms;
        } else {
            APP_TradFx_SetDefaultBreath(fx);
        }
    }

    APP_Rgb8_t res = { 0u, 0u, 0u };

    /* 2. 按模式计算本帧颜色 */
    switch (fx->mode) {
        case APP_TRAD_MODE_OFF: {
            APP_Rgb8_t black = { 0u, 0u, 0u };
            if (fx->fade_elapsed_ms < fx->fade_ms) {
                fx->fade_elapsed_ms = (uint16_t)(fx->fade_elapsed_ms + dt_ms);
                if (fx->fade_elapsed_ms > fx->fade_ms) {
                    fx->fade_elapsed_ms = fx->fade_ms;
                }
            }
            uint16_t t_q8 = (uint16_t)(((uint32_t)fx->fade_elapsed_ms * 256u) / fx->fade_ms);
            APP_Color_LerpRgb8(&fx->fade_start_rgb, &black, t_q8, &res);
            break;
        }

        case APP_TRAD_MODE_SOLID: {
            APP_Rgb8_t target;
            Color_ScalePct(&fx->colors[0], fx->bri_max_pct, &target);
            if (fx->fade_elapsed_ms < fx->fade_ms) {
                fx->fade_elapsed_ms = (uint16_t)(fx->fade_elapsed_ms + dt_ms);
                if (fx->fade_elapsed_ms > fx->fade_ms) {
                    fx->fade_elapsed_ms = fx->fade_ms;
                }
            }
            uint16_t t_q8 = (uint16_t)(((uint32_t)fx->fade_elapsed_ms * 256u) / fx->fade_ms);
            APP_Color_LerpRgb8(&fx->fade_start_rgb, &target, t_q8, &res);
            break;
        }

        case APP_TRAD_MODE_BREATH: {
            fx->phase_ms = (fx->phase_ms + (uint32_t)dt_ms) % (uint32_t)fx->period_ms;
            uint16_t ph_q8 = APP_Color_BreathPhaseQ8(fx->phase_ms, fx->period_ms);
            uint8_t  bri   = (uint8_t)(fx->bri_min_pct +
                             (((uint32_t)(fx->bri_max_pct - fx->bri_min_pct) * ph_q8 + 128u) >> 8));
            Color_ScalePct(&fx->colors[0], bri, &res);
            break;
        }

        case APP_TRAD_MODE_MULTICOLOR: {
            uint8_t next_idx = (uint8_t)((fx->cur_color_idx + 1u) % fx->color_count);
            fx->phase_ms += (uint32_t)dt_ms;
            if (fx->phase_ms >= (uint32_t)fx->period_ms) {
                fx->phase_ms     %= (uint32_t)fx->period_ms;
                fx->cur_color_idx = next_idx;
                next_idx          = (uint8_t)((fx->cur_color_idx + 1u) % fx->color_count);
            }

            if (fx->sub_mode == (uint8_t)APP_TRAD_MULTI_FAST_CUT) {
                /* 周期前 150ms 从上一色平滑 lerp 到当前色，其余时间稳态保持 */
                uint8_t prev_idx = (uint8_t)((fx->cur_color_idx + fx->color_count - 1u) % fx->color_count);
                APP_Rgb8_t c_prev, c_curr;
                Color_ScalePct(&fx->colors[prev_idx], fx->bri_max_pct, &c_prev);
                Color_ScalePct(&fx->colors[fx->cur_color_idx], fx->bri_max_pct, &c_curr);
                uint16_t cut_ms = (fx->period_ms < 150u) ? fx->period_ms : 150u;
                uint16_t t_q8   = (fx->phase_ms >= cut_ms)
                                  ? 256u
                                  : (uint16_t)((fx->phase_ms * 256u) / cut_ms);
                APP_Color_LerpRgb8(&c_prev, &c_curr, t_q8, &res);
            } else if (fx->sub_mode == (uint8_t)APP_TRAD_MULTI_SMOOTH) {
                /* 全周期无极自然过渡至下一色 */
                APP_Rgb8_t c_curr, c_next;
                Color_ScalePct(&fx->colors[fx->cur_color_idx], fx->bri_max_pct, &c_curr);
                Color_ScalePct(&fx->colors[next_idx], fx->bri_max_pct, &c_next);
                uint16_t t_q8 = (uint16_t)((fx->phase_ms * 256u) / (uint32_t)fx->period_ms);
                APP_Color_LerpRgb8(&c_curr, &c_next, t_q8, &res);
            } else {
                /* 呼吸式无极过渡：单色在完整周期内从 0 亮到峰再暗到 0，在谷底无感换色 */
                uint16_t ph_q8 = APP_Color_BreathPhaseQ8(fx->phase_ms, fx->period_ms);
                uint8_t  bri   = (uint8_t)(((uint32_t)fx->bri_max_pct * ph_q8 + 128u) >> 8);
                Color_ScalePct(&fx->colors[fx->cur_color_idx], bri, &res);
            }
            break;
        }

        default:
            APP_TradFx_SetDefaultBreath(fx);
            break;
    }

    fx->last_out_rgb = res;
    *out             = res;
}
