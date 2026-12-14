/**
 * @file    app_light_engine.c
 * @brief   2026-544 100Hz (自适应帧率) 四层球面压感灯光引擎实现
 * @details 在完整保留仿真排雷铁律的基础上，升级全链路精度与低亮零频闪顺滑度：
 *          1. 双节拍同步：100ms 压感逻辑原子更新全部压力与状态机，渲染层绝不直读瞬态压力；
 *          2. 自适应 100Hz：自动按 SPHERE_RENDER_DT_MS (10ms) 等比缩放阻尼 alpha 与涟漪步进，手感与 50Hz 参考完全一致；
 *          3. 全链路 Q8 合成：第 1 层底色、第 2 层泛白/余光、第 3 层涟漪、第 4 层行亮度硬上限全部保留 Q8 小数；
 *          4. 零频闪抖动量化：默认采用纯空间错相 8 级抖动 (0Hz 零频闪)，消除 12.5Hz/25Hz 时间抖动颤动感；
 *          5. 防补色反转：局部泛白混白比严格钳位 <= 1.0，行上限乘法前先钳位 Q8 RGB ∈ [0, 65280]。
 */

#include "app_light_engine.h"
#include "app_fsr.h"
#include "bsp_ws2812.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* 兼容声明：即使未同步修改 app_color_fx.h 也能直接无警告编译 */
extern void APP_TradFx_StepQ8(APP_TradFx_t *fx, uint16_t dt_ms,
                              int32_t *out_r_q8, int32_t *out_g_q8, int32_t *out_b_q8);

/* =============================================================================
 * 内部常量与数据结构 (静态零动态分配)
 * ============================================================================= */
#define ENGINE_RGB_Q8_MAX   (255 * 256) /* 65280 = 255.0 (Q8) */
#define ENGINE_MIX_Q12_MAX  4096u       /* 4096 = 1.000 (第 2 层光区泛白强度 Q12) */

/**
 * @brief   单路光区状态控制块 (第 2 层，标量泛白强度 Q12 彻底消除多区顺序覆写跳变)
 */
typedef struct {
    uint8_t state;            /* APP_LightZoneState_t */
    uint16_t pressure;        /* 本 100ms 周期锁存的归一化压力 (0 ~ 1000) */
    uint16_t deep;            /* 深度基线记录值 (0 ~ 1000) */
    uint16_t mix_q12;         /* 当前局部泛白强度 (Q12: 0 ~ 4096) */
    uint16_t release_mix_q12; /* 松手瞬间锁存的真实泛白强度 (Q12: 余光起点) */
    uint16_t elapsed_ms;      /* 局部余光已过时间 (ms) */
    uint16_t total_ms;        /* 局部余光总时长 2000 + 3 * deep (ms) */
} Engine_Zone_t;

/**
 * @brief   单个球面涟漪对象 (第 3 层)
 */
typedef struct {
    bool active;          /* 槽位是否活跃 */
    uint8_t origin;       /* 圆心光区编号 (0 ~ 9) */
    uint32_t radius_q8;   /* 当前扩散半径 (LUT 单位 << 8) */
    uint16_t speed_q8;    /* 每渲染帧扩散步进 (Q8，已按 SPHERE_RENDER_DT_MS 折算) */
    uint16_t width_q8;    /* 波峰半宽 (LUT 单位 << 8) */
    uint16_t init_env_q8; /* 初始波峰峰值强度 (0 ~ 256) */
    int32_t life_q16;     /* 剩余寿命 (65536 = 1.0 -> <= 328 回收) */
    int32_t decay_q16;    /* 每渲染帧寿命消耗 (追加时 × 3/2) */
} Engine_Ripple_t;

/* =============================================================================
 * 静态私有状态与 Debug 变量
 * ============================================================================= */
static uint8_t s_global_state         = (uint8_t)LIGHT_GLOBAL_STANDBY;
static APP_RgbQ8_t s_curr_base_q8     = {90 * 256, 90 * 256, 90 * 256};
static APP_RgbQ8_t s_recover_start_q8 = {0, 0, 0};
static uint16_t s_recover_elapsed_ms  = 0u;
static uint16_t s_recover_total_ms    = SPHERE_AFTERGLOW_BASE_MS;
static uint16_t s_session_deep_max    = 0u;

static APP_TradFx_t s_trad_fx;
static Engine_Zone_t s_zones[SPHERE_ZONES];
static Engine_Ripple_t s_ripples[SPHERE_RIPPLE_MAX_SLOTS];
static uint16_t s_guard_ms    = 0u;
static uint16_t s_guard_delta = 0u;

static uint32_t s_last_fsr_frame = 0u;
static uint8_t s_focus_zone      = 0u;

#if APP_CFG_ENABLE_DEBUG_WATCH
static uint8_t s_sim_div_cnt = 0u;
APP_LightStatus_t g_light_debug;
volatile uint8_t g_light_sim_en = 0u;
volatile uint16_t g_light_sim_p[SPHERE_ZONES];
#endif

/* =============================================================================
 * 内部定点数学与零频闪量化辅助函数
 * ============================================================================= */

/**
 * @brief   将整型值钳位至 [0, 255]
 * @param   v: 有符号整型输入
 * @retval  钳位后的 uint8_t (0 ~ 255)
 */
static uint8_t ClampU8(int32_t v)
{
    if (v <= 0) {
        return 0u;
    }
    if (v >= 255) {
        return 255u;
    }
    return (uint8_t)v;
}

/**
 * @brief   将 Q8 通道值严格钳位至 [0, 65280] (对应 0.0 ~ 255.0)
 * @param   v_q8: 有符号 Q8 输入
 * @retval  钳位后的 Q8 值
 */
static int32_t ClampQ8(int32_t v_q8)
{
    if (v_q8 <= 0) {
        return 0;
    }
    if (v_q8 >= ENGINE_RGB_Q8_MAX) {
        return ENGINE_RGB_Q8_MAX;
    }
    return v_q8;
}

/**
 * @brief   将 Q8 通道值四舍五入量化为 8-bit 灯珠 PWM 值 (0 ~ 255)
 * @note    极暗非零值 (< 1.0) 保底输出 1，既避免底部低上限行提前熄灭，又彻底防止 0<->1 开关级闪烁
 * @param   val_q8: 已乘完行上限并钳位好的 Q8 通道值 (0 ~ 65280)
 * @retval  输出给 WS2812B 的 8-bit 亮度值 (0 ~ 255)
 */
static uint8_t QuantizeQ8(int32_t val_q8)
{
    if (val_q8 <= 0) {
        return 0u;
    }
    if (val_q8 >= ENGINE_RGB_Q8_MAX) {
        return 255u;
    }
    if (val_q8 < 256) {
        return 1u;
    }
    return (uint8_t)((val_q8 + 128) >> 8);
}

/**
 * @brief   将 Q8 定点 RGB 转换为 8-bit RGB (四舍五入，用于状态快照与调试显示)
 * @param   q8 : Q8 定点色指针
 * @param   out: 输出 8-bit RGB 指针
 * @retval  无
 */
static void RgbQ8ToRgb8(const APP_RgbQ8_t *q8, APP_Rgb8_t *out)
{
    out->r = ClampU8((q8->r + 128) >> 8);
    out->g = ClampU8((q8->g + 128) >> 8);
    out->b = ClampU8((q8->b + 128) >> 8);
}

/**
 * @brief   将按 20ms 帧率标定的阻尼系数 alpha_q8 自动折算到当前 SPHERE_RENDER_DT_MS (如 10ms)
 * @param   alpha_20ms_q8: 20ms 基准下的追随系数 (0 ~ 255)
 * @retval  当前帧率下等效时间常数的追随系数 (1 ~ 255)
 */
static uint8_t ScaleAlphaByDt(uint8_t alpha_20ms_q8)
{
    if (alpha_20ms_q8 == 0u) {
        return 0u;
    }
    uint32_t scaled = ((uint32_t)alpha_20ms_q8 * (uint32_t)SPHERE_RENDER_DT_MS + 10u) / 20u;
    if (scaled < 1u) {
        scaled = 1u;
    } else if (scaled > 255u) {
        scaled = 255u;
    }
    return (uint8_t)scaled;
}

/**
 * @brief   对 Q8 定点 RGB 执行全精度一阶阻尼平滑追随 (无中间 8-bit 量化，保证 100% 收敛)
 * @param   curr_q8  : 当前 Q8 颜色 (就地更新)
 * @param   target_q8: 目标 Q8 颜色
 * @param   alpha_q8 : 追随系数 (1 ~ 255)
 * @retval  无
 */
static void RgbQ8FollowQ8(APP_RgbQ8_t *curr_q8, const APP_RgbQ8_t *target_q8, uint8_t alpha_q8)
{
    const int32_t tgt[3] = {target_q8->r, target_q8->g, target_q8->b};
    int32_t *cur[3]      = {&curr_q8->r, &curr_q8->g, &curr_q8->b};

    for (uint8_t c = 0u; c < 3u; c++) {
        int32_t delta = tgt[c] - *cur[c];
        if (delta == 0) {
            continue;
        }
        int32_t step = (delta * (int32_t)alpha_q8) / 256;
        if (step == 0) {
            step = (delta > 0) ? 1 : -1; /* 消除最后 1 步截断死区 */
        }
        *cur[c] += step;
    }
}

/**
 * @brief   对 Q12 标量强度 (0 ~ 4096) 执行一阶阻尼平滑追随 (带最小步进 ±1 消除截断死区)
 * @param   curr_q12  : 当前 Q12 强度值
 * @param   target_q12: 目标 Q12 强度值
 * @param   alpha_q8  : 追随系数 (1 ~ 255)
 * @retval  更新后的 Q12 强度值 (0 ~ 4096)
 */
static uint16_t FollowScalarQ12(uint16_t curr_q12, uint16_t target_q12, uint8_t alpha_q8)
{
    int32_t delta = (int32_t)target_q12 - (int32_t)curr_q12;
    if (delta == 0) {
        return curr_q12;
    }
    int32_t step = (delta * (int32_t)alpha_q8) / 256;
    if (step == 0) {
        step = (delta > 0) ? 1 : -1;
    }
    int32_t next = (int32_t)curr_q12 + step;
    if (next < 0) {
        return 0u;
    }
    if (next > (int32_t)ENGINE_MIX_Q12_MAX) {
        return (uint16_t)ENGINE_MIX_Q12_MAX;
    }
    return (uint16_t)next;
}

/**
 * @brief   在 Q8 颜色空间按时间比 elapsed/total 执行 Q14 线性插值 (用于 2~5s 丝滑余光恢复)
 * @param   a      : 起点 Q8 颜色
 * @param   b      : 终点 Q8 颜色
 * @param   elapsed: 已过时间 (ms)
 * @param   total  : 总时长 (ms)
 * @param   out    : 输出 Q8 颜色
 * @retval  无
 */
static void RgbQ8LerpRatio(const APP_RgbQ8_t *a, const APP_RgbQ8_t *b,
                           uint16_t elapsed, uint16_t total, APP_RgbQ8_t *out)
{
    if (total == 0u || elapsed >= total) {
        *out = *b;
        return;
    }

    uint32_t t_q14   = ((uint32_t)elapsed * 16384u) / (uint32_t)total;
    uint32_t inv_q14 = 16384u - t_q14;

    out->r = (int32_t)(((uint32_t)ClampQ8(a->r) * inv_q14 + (uint32_t)ClampQ8(b->r) * t_q14 + 8192u) >> 14);
    out->g = (int32_t)(((uint32_t)ClampQ8(a->g) * inv_q14 + (uint32_t)ClampQ8(b->g) * t_q14 + 8192u) >> 14);
    out->b = (int32_t)(((uint32_t)ClampQ8(a->b) * inv_q14 + (uint32_t)ClampQ8(b->b) * t_q14 + 8192u) >> 14);
}

/**
 * @brief   线性插值无符号整型参数 (p_permille ∈ [0, 1000])
 * @param   vmin      : 0‰ 对应值
 * @param   vmax      : 1000‰ 对应值
 * @param   p_permille: 归一化压力 (0 ~ 1000)
 * @retval  插值结果
 */
static uint32_t LerpU32Pm(uint32_t vmin, uint32_t vmax, uint16_t p_permille)
{
    uint32_t p = (p_permille > 1000u) ? 1000u : (uint32_t)p_permille;
    return vmin + ((vmax - vmin) * p + 500u) / 1000u;
}

/* =============================================================================
 * 涟漪对象池管理与 100ms 压感逻辑状态机
 * ============================================================================= */

/**
 * @brief   申请并创建一个新涟漪 (含 200ms 全局保护、追加衰减 ×1.5 与满槽淘汰最弱槽)
 * @param   zone    : 触发光区编号 (0 ~ 9)
 * @param   pressure: 触发时刻归一化压力 (0 ~ 1000)
 * @param   delta   : 触发增量 (0 ~ 1000)
 * @retval  无
 */
static void Engine_SpawnRipple(uint8_t zone, uint16_t pressure, uint16_t delta)
{
    /* 1. 200ms 全局保护窗仲裁 */
    if (s_guard_ms > 0u) {
        if (delta <= s_guard_delta) {
            return; /* 保护期内弱增量直接丢弃 */
        }
        /* 更强增量触发“涟漪追加”：所有活跃旧涟漪衰减速率 × 1.5，扩散速度 speed 不变 */
        for (uint8_t i = 0u; i < SPHERE_RIPPLE_MAX_SLOTS; i++) {
            if (s_ripples[i].active) {
                s_ripples[i].decay_q16 =
                    (s_ripples[i].decay_q16 * (int32_t)SPHERE_RIPPLE_BOOST_NUM + 1) /
                    (int32_t)SPHERE_RIPPLE_BOOST_DEN;
            }
        }
    }

    s_guard_ms    = g_light_tuning.ripple_guard_ms;
    s_guard_delta = delta;

    /* 2. 寻找空闲槽位；若 8 槽全满则淘汰剩余寿命 life 最小的槽位 */
    uint8_t slot_idx = 0u;
    int32_t min_life = 0x7FFFFFFF;
    for (uint8_t i = 0u; i < SPHERE_RIPPLE_MAX_SLOTS; i++) {
        if (!s_ripples[i].active) {
            slot_idx = i;
            break;
        }
        if (s_ripples[i].life_q16 < min_life) {
            min_life = s_ripples[i].life_q16;
            slot_idx = i;
        }
    }

    /* 3. 按压力线性映射扩散距离、波速 (自动按 SPHERE_RENDER_DT_MS 折算)、波峰半宽与初值 */
    uint32_t max_r_q8   = LerpU32Pm(SPHERE_RIPPLE_RADIUS_MIN, SPHERE_RIPPLE_RADIUS_MAX, pressure) << 8;
    uint32_t speed_20ms = LerpU32Pm(SPHERE_RIPPLE_SPEED_MIN_Q8, SPHERE_RIPPLE_SPEED_MAX_Q8, pressure);
    uint16_t speed_q8   = (uint16_t)((speed_20ms * (uint32_t)SPHERE_RENDER_DT_MS + 10u) / 20u);
    uint16_t width_q8   = (uint16_t)LerpU32Pm(SPHERE_RIPPLE_WIDTH_MIN_Q8, SPHERE_RIPPLE_WIDTH_MAX_Q8, pressure);
    uint16_t env_q8     = (uint16_t)LerpU32Pm(SPHERE_RIPPLE_ENV_MIN_Q8, SPHERE_RIPPLE_ENV_MAX_Q8, pressure);

    if (speed_q8 == 0u) {
        speed_q8 = 1u;
    }

    uint32_t total_frames = (max_r_q8 + (uint32_t)width_q8) / (uint32_t)speed_q8;
    if (total_frames < 1u) {
        total_frames = 1u;
    }
    int32_t decay_q16 = (int32_t)(65536u / total_frames);
    if (decay_q16 < 1) {
        decay_q16 = 1;
    }

    Engine_Ripple_t *r = &s_ripples[slot_idx];
    r->active          = true;
    r->origin          = zone;
    r->radius_q8       = 0u;
    r->speed_q8        = speed_q8;
    r->width_q8        = width_q8;
    r->init_env_q8     = env_q8;
    r->life_q16        = 65536;
    r->decay_q16       = decay_q16;
}

/**
 * @brief   100ms 压感逻辑原子节拍 (锁存压力 -> 推进 10 光区状态机 -> 推进全局状态机)
 * @param   in_p: 本周期 10 路归一化压力数组 (0 ~ 1000)
 * @retval  无
 */
static void Engine_StepFsr100ms(const uint16_t in_p[SPHERE_ZONES])
{
    uint16_t active_th = g_light_tuning.press_active_th;
    uint16_t delta_th  = g_light_tuning.ripple_delta_th;
    uint16_t unlock_pm = g_light_tuning.unlock_remain_pm;

    bool any_active_now = false;
    uint16_t top_p      = 0u;

    /* 1. 原子锁存 10 路压力并推进 10 路独立光区三状态机 */
    for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
        uint16_t p        = (in_p[z] > 1000u) ? 1000u : in_p[z];
        Engine_Zone_t *zn = &s_zones[z];
        zn->pressure      = p;

        if (p > active_th) {
            any_active_now = true;
            if (p > top_p) {
                top_p        = p;
                s_focus_zone = z;
            }

            if (zn->state != (uint8_t)LIGHT_ZONE_ACTIVE) {
                if (zn->state == (uint8_t)LIGHT_ZONE_IDLE) {
                    /* 初次按下从 0 泛白强度起步，经阻尼平滑提亮，避免首帧突跳 */
                    zn->mix_q12 = 0u;
                }
                zn->state = (uint8_t)LIGHT_ZONE_ACTIVE;
                zn->deep  = p;
                Engine_SpawnRipple(z, p, p);
            } else {
                /* 持续按压：先判减少 70% 回退解锁，再判增量触发新涟漪 */
                uint16_t unlock_th = (uint16_t)(((uint32_t)zn->deep * unlock_pm) / 1000u);
                if (p <= unlock_th) {
                    zn->deep = p;
                } else if (p >= (uint16_t)(zn->deep + delta_th)) {
                    uint16_t delta = (uint16_t)(p - zn->deep);
                    zn->deep       = p;
                    Engine_SpawnRipple(z, p, delta);
                }
            }

            if (zn->deep > s_session_deep_max) {
                s_session_deep_max = zn->deep;
            }
        } else {
            if (zn->state == (uint8_t)LIGHT_ZONE_ACTIVE) {
                zn->state           = (uint8_t)LIGHT_ZONE_RECOVERING;
                zn->release_mix_q12 = zn->mix_q12;
                zn->elapsed_ms      = 0u;
                zn->total_ms        = (uint16_t)(SPHERE_AFTERGLOW_BASE_MS +
                                                 ((uint32_t)SPHERE_AFTERGLOW_EXTRA_MS * zn->deep) / 1000u);
                zn->deep            = 0u;
            }
        }
    }

    /* 2. 更新全局三状态机 */
    if (any_active_now) {
        if (s_global_state != (uint8_t)LIGHT_GLOBAL_ACTIVE &&
            g_light_tuning.press_cancels_trad != 0u &&
            !s_trad_fx.is_default_standby) {
            APP_TradFx_SetDefaultBreath(&s_trad_fx);
        }
        s_global_state = (uint8_t)LIGHT_GLOBAL_ACTIVE;
    } else if (s_global_state == (uint8_t)LIGHT_GLOBAL_ACTIVE) {
        s_global_state       = (uint8_t)LIGHT_GLOBAL_RECOVERING;
        s_recover_start_q8   = s_curr_base_q8;
        s_recover_elapsed_ms = 0u;
        s_recover_total_ms   = (uint16_t)(SPHERE_AFTERGLOW_BASE_MS +
                                        ((uint32_t)SPHERE_AFTERGLOW_EXTRA_MS * s_session_deep_max) / 1000u);
        s_session_deep_max   = 0u;

        /* 松手后自动重置一次默认 0x11 白色呼吸待机 (从谷底起步并重新计时) */
        if (s_trad_fx.is_default_standby || s_trad_fx.mode == (uint8_t)APP_TRAD_MODE_OFF) {
            APP_TradFx_SetDefaultBreath(&s_trad_fx);
        }
    }
}

/* =============================================================================
 * 对外公开控制 API 实现
 * ============================================================================= */

/**
 * @brief   初始化四层球面灯光引擎
 * @param   无
 * @retval  无
 */
void APP_LightEngine_Init(void)
{
    APP_SphereCfg_Init();

    s_global_state       = (uint8_t)LIGHT_GLOBAL_STANDBY;
    s_curr_base_q8.r     = 0;
    s_curr_base_q8.g     = 0;
    s_curr_base_q8.b     = 0;
    s_recover_start_q8   = s_curr_base_q8;
    s_recover_elapsed_ms = 0u;
    s_recover_total_ms   = SPHERE_AFTERGLOW_BASE_MS;
    s_session_deep_max   = 0u;

    memset(s_zones, 0, sizeof(s_zones));
    memset(s_ripples, 0, sizeof(s_ripples));
    s_guard_ms       = 0u;
    s_guard_delta    = 0u;
    s_last_fsr_frame = 0u;
    s_focus_zone     = 0u;

    memset(&s_trad_fx, 0, sizeof(s_trad_fx));
    APP_TradFx_SetDefaultBreath(&s_trad_fx);

#if APP_CFG_ENABLE_DEBUG_WATCH
    s_sim_div_cnt = 0u;
    memset(&g_light_debug, 0, sizeof(g_light_debug));
    g_light_sim_en = 0u;
    memset((void *)g_light_sim_p, 0, sizeof(g_light_sim_p));
#endif
}

/**
 * @brief   引擎主渲染步进 (保留原函数名兼容头文件，实际按 SPHERE_RENDER_DT_MS = 10ms / 100Hz 运行)
 * @param   无
 * @retval  无
 */
void APP_LightEngine_Tick20ms(void)
{
    const uint8_t base_alpha_eff = ScaleAlphaByDt(g_light_tuning.base_follow_q8);
    const uint8_t zone_alpha_eff = ScaleAlphaByDt(g_light_tuning.zone_follow_q8);

    /* 0. 推进全局涟漪保护计时 */
    if (s_guard_ms > SPHERE_RENDER_DT_MS) {
        s_guard_ms = (uint16_t)(s_guard_ms - SPHERE_RENDER_DT_MS);
    } else {
        s_guard_ms = 0u;
    }

    /* 1. 同步 100ms 压感逻辑节拍 */
#if APP_CFG_ENABLE_DEBUG_WATCH
    if (g_light_sim_en != 0u) {
        uint8_t sim_div_target = (uint8_t)((100u + SPHERE_RENDER_DT_MS - 1u) / SPHERE_RENDER_DT_MS);
        if (sim_div_target < 1u) {
            sim_div_target = 1u;
        }
        s_sim_div_cnt++;
        if (s_sim_div_cnt >= sim_div_target) { /* 100Hz 下 10 × 10ms = 100ms */
            s_sim_div_cnt = 0u;
            uint16_t sim_snap[SPHERE_ZONES];
            for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
                sim_snap[z] = g_light_sim_p[z];
            }
            Engine_StepFsr100ms(sim_snap);
        }
    } else
#endif
    {
        APP_FSR_Snapshot_t fsr_snap;
        APP_FSR_GetSnapshot(&fsr_snap);
        if (fsr_snap.frame_cnt != s_last_fsr_frame) {
            s_last_fsr_frame = fsr_snap.frame_cnt;
            Engine_StepFsr100ms(fsr_snap.norm_permille);
        }
    }

    /* 2. 第 1 层：推进高精度 Q8 后台传统模式，并更新全局底色 s_curr_base_q8 */
    APP_RgbQ8_t standby_q8;
    APP_TradFx_StepQ8(&s_trad_fx, SPHERE_RENDER_DT_MS,
                      &standby_q8.r, &standby_q8.g, &standby_q8.b);

    uint16_t max_p = 0u;
    if (s_global_state == (uint8_t)LIGHT_GLOBAL_ACTIVE) {
        for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
            if (s_zones[z].pressure > max_p) {
                max_p = s_zones[z].pressure;
            }
        }
        APP_Rgb8_t tgt_base8;
        APP_RgbQ8_t tgt_base_q8;
        uint16_t bg_min_q8 = (uint16_t)(((uint32_t)g_light_tuning.bg_scale_min_pm * 256u + 500u) / 1000u);
        uint16_t bg_max_q8 = (uint16_t)(((uint32_t)g_light_tuning.bg_scale_max_pm * 256u + 500u) / 1000u);
        APP_Color_PressureToBaseRgb(max_p, bg_min_q8, bg_max_q8, &tgt_base8);
        tgt_base_q8.r = (int32_t)tgt_base8.r << 8;
        tgt_base_q8.g = (int32_t)tgt_base8.g << 8;
        tgt_base_q8.b = (int32_t)tgt_base8.b << 8;
        RgbQ8FollowQ8(&s_curr_base_q8, &tgt_base_q8, base_alpha_eff);
    } else if (s_global_state == (uint8_t)LIGHT_GLOBAL_RECOVERING) {
        s_recover_elapsed_ms = (uint16_t)(s_recover_elapsed_ms + SPHERE_RENDER_DT_MS);
        if (s_recover_elapsed_ms >= s_recover_total_ms) {
            s_recover_elapsed_ms = s_recover_total_ms;
            s_global_state       = (uint8_t)LIGHT_GLOBAL_STANDBY;
        }
        RgbQ8LerpRatio(&s_recover_start_q8, &standby_q8,
                       s_recover_elapsed_ms, s_recover_total_ms, &s_curr_base_q8);
    } else {
        RgbQ8FollowQ8(&s_curr_base_q8, &standby_q8, base_alpha_eff);
    }

    /* 3. 第 2 层：推进 10 光区局部泛白强度与独立余光 (Q12 标量，顺序无关截断累加) */
    uint8_t  act_zones[SPHERE_ZONES];
    uint16_t act_zone_mix_q12[SPHERE_ZONES];
    uint8_t  act_zone_cnt = 0u;

    for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
        Engine_Zone_t *zn = &s_zones[z];
        if (zn->state == (uint8_t)LIGHT_ZONE_IDLE) {
            continue;
        }

        if (zn->state == (uint8_t)LIGHT_ZONE_ACTIVE) {
            /* 严格钳位 whiten_mix <= 1000‰，彻底杜绝高倍率系数引发通道过冲反转补色 */
            uint32_t mix_pm = ((uint32_t)zn->pressure * (uint32_t)g_light_tuning.whiten_coeff_pm) / 1000u;
            if (mix_pm > 1000u) {
                mix_pm = 1000u;
            }
            uint16_t tgt_mix_q12 = (uint16_t)((mix_pm * ENGINE_MIX_Q12_MAX + 500u) / 1000u);
            zn->mix_q12          = FollowScalarQ12(zn->mix_q12, tgt_mix_q12, zone_alpha_eff);
            act_zone_mix_q12[act_zone_cnt] = zn->mix_q12;
            act_zones[act_zone_cnt++]      = z;
        } else {
            /* LIGHT_ZONE_RECOVERING：泛白强度在 2~5s 内线性归零，切 IDLE 瞬间连续无跳变 */
            zn->elapsed_ms = (uint16_t)(zn->elapsed_ms + SPHERE_RENDER_DT_MS);
            if (zn->elapsed_ms >= zn->total_ms) {
                zn->mix_q12 = 0u;
                zn->state   = (uint8_t)LIGHT_ZONE_IDLE;
                continue;
            }
            uint32_t remain_ms = (uint32_t)(zn->total_ms - zn->elapsed_ms);
            zn->mix_q12        = (uint16_t)(((uint32_t)zn->release_mix_q12 * remain_ms) / (uint32_t)zn->total_ms);
            if (zn->mix_q12 > 0u) {
                act_zone_mix_q12[act_zone_cnt] = zn->mix_q12;
                act_zones[act_zone_cnt++]      = z;
            }
        }
    }

    /* 4. 第 3 层：推进 8 槽涟漪半径与寿命，计算尾段 Smoothstep 缓出包络 */
    uint8_t act_rips[SPHERE_RIPPLE_MAX_SLOTS];
    uint16_t act_rip_env[SPHERE_RIPPLE_MAX_SLOTS];
    uint8_t act_rip_cnt = 0u;

    for (uint8_t i = 0u; i < SPHERE_RIPPLE_MAX_SLOTS; i++) {
        Engine_Ripple_t *r = &s_ripples[i];
        if (!r->active) {
            continue;
        }
        r->radius_q8 += (uint32_t)r->speed_q8;
        r->life_q16 -= r->decay_q16;
        if (r->life_q16 <= (int32_t)SPHERE_RIPPLE_LIFE_EPS_Q16) {
            r->active = false;
            continue;
        }

        uint32_t smooth_q8 = 256u;
        if (r->life_q16 < (int32_t)SPHERE_RIPPLE_FADE_TAIL_Q16) {
            uint32_t fade_q8 = ((uint32_t)r->life_q16 * 256u) / SPHERE_RIPPLE_FADE_TAIL_Q16;
            smooth_q8        = (fade_q8 * fade_q8 * (768u - 2u * fade_q8)) >> 16;
        }
        act_rip_env[act_rip_cnt] = (uint16_t)(((uint32_t)r->init_env_q8 * smooth_q8) >> 8);
        act_rips[act_rip_cnt++]  = i;
    }

    /* 5. 第 4 层：自动电源门控 + 流式全 Q8 逐灯珠合成，异步提交 DMA */
    bool want_sleep = (s_trad_fx.mode == (uint8_t)APP_TRAD_MODE_OFF) &&
                      (s_global_state == (uint8_t)LIGHT_GLOBAL_STANDBY) &&
                      (act_zone_cnt == 0u) && (act_rip_cnt == 0u) &&
                      (s_curr_base_q8.r <= 0) && (s_curr_base_q8.g <= 0) && (s_curr_base_q8.b <= 0);

    if (want_sleep) {
        if (BSP_WS2812_IsPowerOn()) {
            BSP_WS2812_ClearAll();
            (void)BSP_WS2812_Refresh();
            BSP_WS2812_PowerOff();
        }
    } else {
        if (!BSP_WS2812_IsPowerOn()) {
            BSP_WS2812_PowerOn();
        }

        bool     is_peek    = (g_light_tuning.output_mode == SPHERE_OUT_PEEK_10);
        uint16_t render_cnt = is_peek ? SPHERE_PEEK_COUNT : SPHERE_LEDS;

        if (is_peek) {
            BSP_WS2812_ClearAll();
        }

        for (uint16_t k = 0u; k < render_cnt; k++) {
            uint16_t logic_idx;
            uint16_t phys_idx;

            if (is_peek) {
                logic_idx = g_peek_logic_idx[k];
                if (logic_idx >= SPHERE_LEDS) {
                    logic_idx = 0u;
                }
                phys_idx = k;
            } else {
                logic_idx = k;
                phys_idx  = APP_SphereCfg_LogicToPhys(logic_idx);
            }

            uint8_t row = (uint8_t)(logic_idx % SPHERE_ROWS);

            /* 5.1 第 1 层基础色 (直接继承 Q8 小数精度) */
            int32_t cr = s_curr_base_q8.r;
            int32_t cg = s_curr_base_q8.g;
            int32_t cb = s_curr_base_q8.b;

            /* 5.2 第 2 层叠加活跃光区局部泛白/余光 (顺序无关截断累加，杜绝邻区消散抹暗与跳变) */
            if (act_zone_cnt > 0u) {
                uint32_t mix_sum_q12 = 0u;
                for (uint8_t a = 0u; a < act_zone_cnt; a++) {
                    uint8_t w = g_zone_weight_lut[act_zones[a]][logic_idx];
                    if (w == 0u) {
                        continue;
                    }
                    mix_sum_q12 += ((uint32_t)w * (uint32_t)act_zone_mix_q12[a] + 127u) / 255u;
                }
                if (mix_sum_q12 > ENGINE_MIX_Q12_MAX) {
                    mix_sum_q12 = ENGINE_MIX_Q12_MAX;
                }
                if (mix_sum_q12 > 0u) {
                    int32_t wt_q8 = (int32_t)g_light_tuning.zone_white_target << 8;
                    cr += ((wt_q8 - cr) * (int32_t)mix_sum_q12) >> 12;
                    cg += ((wt_q8 - cg) * (int32_t)mix_sum_q12) >> 12;
                    cb += ((wt_q8 - cb) * (int32_t)mix_sum_q12) >> 12;
                }
            }

            /* 5.3 第 3 层叠加所有活跃球面涟漪波峰 (Q8 向 65280 纯白提拉) */
            if (act_rip_cnt > 0u) {
                uint32_t w_rip_sum_q8 = 0u;
                for (uint8_t a = 0u; a < act_rip_cnt; a++) {
                    const Engine_Ripple_t *r = &s_ripples[act_rips[a]];
                    uint32_t d_q8            = ((uint32_t)g_zone_dist_lut[r->origin][logic_idx]) << 8;
                    uint32_t diff_q8         = (d_q8 >= r->radius_q8) ? (d_q8 - r->radius_q8) : (r->radius_q8 - d_q8);
                    if (diff_q8 < (uint32_t)r->width_q8) {
                        uint32_t u_q8   = (diff_q8 << 8) / (uint32_t)r->width_q8;
                        uint32_t win_q8 = 256u - ((u_q8 * u_q8) >> 8);
                        w_rip_sum_q8 += (win_q8 * (uint32_t)act_rip_env[a]) >> 8;
                    }
                }
                if (w_rip_sum_q8 > 0u) {
                    if (w_rip_sum_q8 > 256u) {
                        w_rip_sum_q8 = 256u;
                    }
                    cr += ((ENGINE_RGB_Q8_MAX - cr) * (int32_t)w_rip_sum_q8) >> 8;
                    cg += ((ENGINE_RGB_Q8_MAX - cg) * (int32_t)w_rip_sum_q8) >> 8;
                    cb += ((ENGINE_RGB_Q8_MAX - cb) * (int32_t)w_rip_sum_q8) >> 8;
                }
            }

            /* 5.4 第 4 层终审 Q8 钳位 -> 行绝对亮度硬上限 (保留 Q8 小数) -> 量化输出 */
            cr = ClampQ8(cr);
            cg = ClampQ8(cg);
            cb = ClampQ8(cb);

            if (g_light_tuning.enable_row_cap != 0u) {
                int32_t cap = (int32_t)g_row_bri_limit[row];
                cr          = (cr * cap + 127) / 255;
                cg          = (cg * cap + 127) / 255;
                cb          = (cb * cap + 127) / 255;
            }

            uint8_t out_r = QuantizeQ8(cr);
            uint8_t out_g = QuantizeQ8(cg);
            uint8_t out_b = QuantizeQ8(cb);

            BSP_WS2812_SetPixel(phys_idx, out_r, out_g, out_b);
        }

        (void)BSP_WS2812_Refresh();
    }

#if APP_CFG_ENABLE_DEBUG_WATCH
    /* 6. 更新 Keil Watch 实时状态看板 */
    g_light_debug.global_state    = s_global_state;
    g_light_debug.trad_mode       = s_trad_fx.mode;
    g_light_debug.trad_remain_s   = (uint16_t)(s_trad_fx.remain_ms / 1000u);
    g_light_debug.max_pressure    = max_p;
    g_light_debug.active_ripples  = act_rip_cnt;
    g_light_debug.guard_remain_ms = s_guard_ms;
    g_light_debug.focus_zone      = s_focus_zone;
    RgbQ8ToRgb8(&s_curr_base_q8, &g_light_debug.curr_base_rgb);
    for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
        g_light_debug.zone_states[z] = s_zones[z].state;
    }
#endif
}

/**
 * @brief   获取当前引擎运行状态只读快照
 * @param   out: 输出状态结构体指针
 * @retval  无
 */
void APP_LightEngine_GetStatus(APP_LightStatus_t *out)
{
    if (out == NULL) {
        return;
    }

    taskENTER_CRITICAL();
    out->global_state    = s_global_state;
    out->trad_mode       = s_trad_fx.mode;
    out->trad_remain_s   = (uint16_t)(s_trad_fx.remain_ms / 1000u);
    out->guard_remain_ms = s_guard_ms;
    out->focus_zone      = s_focus_zone;
    RgbQ8ToRgb8(&s_curr_base_q8, &out->curr_base_rgb);

    uint16_t max_p = 0u;
    for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
        out->zone_states[z] = s_zones[z].state;
        if (s_zones[z].pressure > max_p) {
            max_p = s_zones[z].pressure;
        }
    }
    out->max_pressure = max_p;

    uint8_t r_cnt = 0u;
    for (uint8_t i = 0u; i < SPHERE_RIPPLE_MAX_SLOTS; i++) {
        if (s_ripples[i].active) {
            r_cnt++;
        }
    }
    out->active_ripples = r_cnt;
    taskEXIT_CRITICAL();
}

/**
 * @brief   设置单色常亮模式 (0x10，默认 500ms 平滑过渡)
 * @param   color     : 目标 RGB
 * @param   bri_pct   : 亮度 (0 ~ 100)
 * @param   duration_s: 持续时长 (秒)
 * @retval  无
 */
void APP_LightEngine_SetSolid(APP_Rgb8_t color, uint8_t bri_pct, uint16_t duration_s)
{
    taskENTER_CRITICAL();
    APP_TradFx_SetSolid(&s_trad_fx, color, bri_pct, duration_s, 500u);
    taskEXIT_CRITICAL();
}

/**
 * @brief   设置单色呼吸模式 (0x11)
 * @param   color      : 目标 RGB
 * @param   bri_min_pct: 最低亮度 (0 ~ 100)
 * @param   bri_max_pct: 最高亮度 (0 ~ 100)
 * @param   period_ms  : 呼吸周期 (ms)
 * @param   duration_s : 持续时长 (秒)
 * @retval  无
 */
void APP_LightEngine_SetBreath(APP_Rgb8_t color, uint8_t bri_min_pct, uint8_t bri_max_pct,
                               uint16_t period_ms, uint16_t duration_s)
{
    taskENTER_CRITICAL();
    APP_TradFx_SetBreath(&s_trad_fx, color, bri_min_pct, bri_max_pct, period_ms, duration_s);
    taskEXIT_CRITICAL();
}

/**
 * @brief   设置多色变幻模式 (0x12)
 * @param   colors    : 颜色数组指针
 * @param   count     : 颜色数 (2 ~ 16)
 * @param   sub_mode  : 子模式 (0 ~ 2)
 * @param   bri_pct   : 整体亮度 (0 ~ 100)
 * @param   step_ms   : 单色周期 (ms)
 * @param   duration_s: 持续时长 (秒)
 * @retval  true-成功; false-参数非法
 */
bool APP_LightEngine_SetMultiColor(const APP_Rgb8_t *colors, uint8_t count,
                                   uint8_t sub_mode, uint8_t bri_pct,
                                   uint16_t step_ms, uint16_t duration_s)
{
    bool ok;
    taskENTER_CRITICAL();
    ok = APP_TradFx_SetMultiColor(&s_trad_fx, colors, count, sub_mode, bri_pct, step_ms, duration_s);
    taskEXIT_CRITICAL();
    return ok;
}

/**
 * @brief   休眠或唤醒灯带 (0x13)
 * @param   sleep: true=平滑熄灭并由渲染循环自动切断灯带电源; false=恢复默认白色呼吸并自动上电
 * @retval  无
 */
void APP_LightEngine_SetSleep(bool sleep)
{
    taskENTER_CRITICAL();
    if (sleep) {
        s_global_state     = (uint8_t)LIGHT_GLOBAL_STANDBY;
        s_session_deep_max = 0u;
        memset(s_zones, 0, sizeof(s_zones));
        memset(s_ripples, 0, sizeof(s_ripples));
        APP_TradFx_SetOff(&s_trad_fx, 500u);
    } else {
        APP_TradFx_SetDefaultBreath(&s_trad_fx);
    }
    taskEXIT_CRITICAL();
}
