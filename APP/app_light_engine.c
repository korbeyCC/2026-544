/**
 * @file    app_light_engine.c
 * @brief   2026-544 50Hz 四层球面压感灯光引擎实现 (1:1 移植自 Tools/sim_sphere.py)
 * @details 严格保留仿真验证的全部排雷铁律：
 *          1. 双节拍同步：100ms 压感逻辑原子更新全部压力与状态机，20ms 渲染层绝不直读瞬态压力；
 *          2. Q8 定点阻尼：防低位截断卡死，任何模式切换零硬切；
 *          3. 防补色反转：局部泛白混白比严格钳位 <= 1.0，行上限乘法前先钳位 RGB ∈ [0, 255]；
 *          4. 涟漪寿命缓出：按总行程反推 decay，仅凭 life <= eps 回收 + 尾段 40% Smoothstep 缓出；
 *          5. 流式像素合成：不分配 450B canvas 数组，逐颗算完四层即写入 WS2812B 显存，极省 SRAM。
 */

#include "app_light_engine.h"
#include "app_fsr.h"
#include "bsp_ws2812.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* =============================================================================
 * 1. 内部数据结构 (静态零动态分配)
 * ============================================================================= */

/**
 * @brief 单路光区状态控制块 (第 2 层)
 */
typedef struct {
    uint8_t    state;         /* APP_LightZoneState_t */
    uint16_t   pressure;      /* 本 100ms 周期锁存的归一化压力 (0 ~ 1000) */
    uint16_t   deep;          /* 深度基线记录值 (0 ~ 1000) */
    APP_RgbQ8_t color_q8;     /* 当前局部颜色 (Q8 定点) */
    APP_Rgb8_t release_rgb;   /* 松手瞬间锁存的真实泛白色 (余光起点) */
    uint16_t   elapsed_ms;    /* 局部余光已过时间 (ms) */
    uint16_t   total_ms;      /* 局部余光总时长 2000 + 3 * deep (ms) */
} Engine_Zone_t;

/**
 * @brief 单个球面涟漪对象 (第 3 层)
 */
typedef struct {
    bool     active;          /* 槽位是否活跃 */
    uint8_t  origin;          /* 圆心光区编号 (0 ~ 9) */
    uint32_t radius_q8;       /* 当前扩散半径 (LUT 单位 << 8) */
    uint16_t speed_q8;        /* 每 20ms 帧扩散步进 (Q8) */
    uint16_t width_q8;        /* 波峰半宽 (LUT 单位 << 8) */
    uint16_t init_env_q8;     /* 初始波峰峰值强度 (0 ~ 256) */
    int32_t  life_q16;        /* 剩余寿命 (65536 = 1.0 -> <= 328 回收) */
    int32_t  decay_q16;       /* 每 20ms 帧寿命消耗 (追加时 × 3/2) */
} Engine_Ripple_t;

/* =============================================================================
 * 2. 静态私有状态与 Debug 变量
 * ============================================================================= */
static uint8_t         s_global_state       = (uint8_t)LIGHT_GLOBAL_STANDBY;
static APP_RgbQ8_t     s_curr_base_q8       = { 90 * 256, 90 * 256, 90 * 256 };
static APP_Rgb8_t      s_recover_start_rgb  = { 0u, 0u, 0u };
static uint16_t        s_recover_elapsed_ms = 0u;
static uint16_t        s_recover_total_ms   = SPHERE_AFTERGLOW_BASE_MS;
static uint16_t        s_session_deep_max   = 0u;

static APP_TradFx_t    s_trad_fx;
static Engine_Zone_t   s_zones[SPHERE_ZONES];
static Engine_Ripple_t s_ripples[SPHERE_RIPPLE_MAX_SLOTS];
static uint16_t        s_guard_ms           = 0u;
static uint16_t        s_guard_delta        = 0u;

static uint32_t        s_last_fsr_frame     = 0u;
static uint8_t         s_focus_zone         = 0u;

#if APP_CFG_ENABLE_DEBUG_WATCH
static uint8_t     s_sim_div_cnt  = 0u;
APP_LightStatus_t  g_light_debug;
volatile uint8_t   g_light_sim_en = 0u;
volatile uint16_t  g_light_sim_p[SPHERE_ZONES];
#endif

/* =============================================================================
 * 3. 内部定点数学与辅助函数
 * ============================================================================= */

/**
 * @brief  将整型值钳位至 [0, 255]
 * @param  v: 有符号整型输入
 * @retval 钳位后的 uint8_t (0 ~ 255)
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
 * @brief  按所在行绝对亮度硬上限缩放单通道输出，非零输入保底为 1（防止底部低上限灯珠提前熄灭）
 * @param  val: 缩放前单通道色值 (0 ~ 255)
 * @param  cap: 该行绝对亮度上限系数 (0 ~ 255)
 * @retval 缩放后的单通道输出值 (0 ~ 255)
 */
static uint8_t ScaleByRowCap(uint8_t val, uint8_t cap)
{
    if (val == 0u || cap == 0u) {
        return 0u;
    }
    uint8_t scaled = (uint8_t)(((uint16_t)val * cap + 127u) / 255u);
    return (scaled == 0u) ? 1u : scaled;
}

/**
 * @brief  将 Q8 定点 RGB 转换为 8-bit RGB (四舍五入并安全钳位)
 * @param  q8 : Q8 定点色指针
 * @param  out: 输出 8-bit RGB 指针
 * @retval 无
 */
static void RgbQ8ToRgb8(const APP_RgbQ8_t *q8, APP_Rgb8_t *out)
{
    out->r = ClampU8((q8->r + 128) >> 8);
    out->g = ClampU8((q8->g + 128) >> 8);
    out->b = ClampU8((q8->b + 128) >> 8);
}

/**
 * @brief  将 8-bit RGB 写入 Q8 定点结构
 * @param  rgb: 8-bit RGB 指针
 * @param  q8 : 目标 Q8 定点色指针
 * @retval 无
 */
static void Rgb8ToRgbQ8(const APP_Rgb8_t *rgb, APP_RgbQ8_t *q8)
{
    q8->r = ((int32_t)rgb->r) << 8;
    q8->g = ((int32_t)rgb->g) << 8;
    q8->b = ((int32_t)rgb->b) << 8;
}

/**
 * @brief  对 Q8 定点 RGB 执行一阶阻尼平滑追随 (防整数截断死区，保证 100% 收敛)
 * @param  curr_q8 : 当前 Q8 颜色 (就地更新)
 * @param  target  : 目标 8-bit 颜色
 * @param  alpha_q8: 追随系数 (1 ~ 255, 256 表示直接跳到目标)
 * @retval 无
 */
static void RgbQ8Follow(APP_RgbQ8_t *curr_q8, const APP_Rgb8_t *target, uint8_t alpha_q8)
{
    int32_t tgt[3] = {
        ((int32_t)target->r) << 8,
        ((int32_t)target->g) << 8,
        ((int32_t)target->b) << 8
    };
    int32_t *cur[3] = { &curr_q8->r, &curr_q8->g, &curr_q8->b };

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
 * @brief  线性插值无符号整型参数 (p_permille ∈ [0, 1000])
 * @param  vmin      : 0‰ 对应值
 * @param  vmax      : 1000‰ 对应值
 * @param  p_permille: 归一化压力 (0 ~ 1000)
 * @retval 插值结果
 */
static uint32_t LerpU32Pm(uint32_t vmin, uint32_t vmax, uint16_t p_permille)
{
    uint32_t p = (p_permille > 1000u) ? 1000u : (uint32_t)p_permille;
    return vmin + ((vmax - vmin) * p + 500u) / 1000u;
}

/* =============================================================================
 * 4. 涟漪对象池管理与 100ms 压感逻辑状态机
 * ============================================================================= */

/**
 * @brief  申请并创建一个新涟漪 (含 200ms 全局保护、追加衰减 ×1.5 与满槽淘汰最弱槽)
 * @param  zone    : 触发光区编号 (0 ~ 9)
 * @param  pressure: 触发时刻归一化压力 (0 ~ 1000)
 * @param  delta   : 触发增量 (0 ~ 1000)
 * @retval 无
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

    /* 3. 按压力线性映射扩散距离、波速、波峰半宽与初值，并反推每帧寿命衰减量 */
    uint32_t max_r_q8 = LerpU32Pm(SPHERE_RIPPLE_RADIUS_MIN, SPHERE_RIPPLE_RADIUS_MAX, pressure) << 8;
    uint16_t speed_q8 = (uint16_t)LerpU32Pm(SPHERE_RIPPLE_SPEED_MIN_Q8, SPHERE_RIPPLE_SPEED_MAX_Q8, pressure);
    uint16_t width_q8 = (uint16_t)LerpU32Pm(SPHERE_RIPPLE_WIDTH_MIN_Q8, SPHERE_RIPPLE_WIDTH_MAX_Q8, pressure);
    uint16_t env_q8   = (uint16_t)LerpU32Pm(SPHERE_RIPPLE_ENV_MIN_Q8,   SPHERE_RIPPLE_ENV_MAX_Q8,   pressure);

    if (speed_q8 == 0u) {
        speed_q8 = SPHERE_RIPPLE_SPEED_MIN_Q8;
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
    r->active      = true;
    r->origin      = zone;
    r->radius_q8   = 0u;
    r->speed_q8    = speed_q8;
    r->width_q8    = width_q8;
    r->init_env_q8 = env_q8;
    r->life_q16    = 65536;
    r->decay_q16   = decay_q16;
}

/**
 * @brief  100ms 压感逻辑原子节拍 (锁存压力 -> 推进 10 光区状态机 -> 推进全局状态机)
 * @param  in_p: 本周期 10 路归一化压力数组 (0 ~ 1000)
 * @retval 无
 */
static void Engine_StepFsr100ms(const uint16_t in_p[SPHERE_ZONES])
{
    APP_Rgb8_t curr_base;
    RgbQ8ToRgb8(&s_curr_base_q8, &curr_base);

    uint16_t active_th = g_light_tuning.press_active_th;
    uint16_t delta_th  = g_light_tuning.ripple_delta_th;
    uint16_t unlock_pm = g_light_tuning.unlock_remain_pm;

    bool     any_active_now = false;
    uint16_t top_p          = 0u;

    /* 1. 原子锁存 10 路压力并推进 10 路独立光区三状态机 */
    for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
        uint16_t p = (in_p[z] > 1000u) ? 1000u : in_p[z];
        Engine_Zone_t *zn = &s_zones[z];
        zn->pressure = p;

        if (p > active_th) {
            any_active_now = true;
            if (p > top_p) {
                top_p        = p;
                s_focus_zone = z;
            }

            if (zn->state != (uint8_t)LIGHT_ZONE_ACTIVE) {
                if (zn->state == (uint8_t)LIGHT_ZONE_IDLE) {
                    /* 初次按下从当前底色起步，经阻尼平滑泛白，避免首帧突跳 */
                    Rgb8ToRgbQ8(&curr_base, &zn->color_q8);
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
                    zn->deep = p;
                    Engine_SpawnRipple(z, p, delta);
                }
            }

            if (zn->deep > s_session_deep_max) {
                s_session_deep_max = zn->deep;
            }
        } else {
            if (zn->state == (uint8_t)LIGHT_ZONE_ACTIVE) {
                zn->state      = (uint8_t)LIGHT_ZONE_RECOVERING;
                RgbQ8ToRgb8(&zn->color_q8, &zn->release_rgb);
                zn->elapsed_ms = 0u;
                zn->total_ms   = (uint16_t)(SPHERE_AFTERGLOW_BASE_MS +
                                            ((uint32_t)SPHERE_AFTERGLOW_EXTRA_MS * zn->deep) / 1000u);
                zn->deep       = 0u;
            }
        }
    }

    /* 2. 更新全局三状态机 */
    if (any_active_now) {
        /* 若配置了“按压取消临时传统模式”，则在初次进入 ACTIVE 时重置后台待机为默认白呼吸 */
        if (s_global_state != (uint8_t)LIGHT_GLOBAL_ACTIVE &&
            g_light_tuning.press_cancels_trad != 0u &&
            !s_trad_fx.is_default_standby) {
            APP_TradFx_SetDefaultBreath(&s_trad_fx);
        }
        s_global_state = (uint8_t)LIGHT_GLOBAL_ACTIVE;
    } else if (s_global_state == (uint8_t)LIGHT_GLOBAL_ACTIVE) {
        s_global_state       = (uint8_t)LIGHT_GLOBAL_RECOVERING;
        s_recover_start_rgb  = curr_base;
        s_recover_elapsed_ms = 0u;
        s_recover_total_ms   = (uint16_t)(SPHERE_AFTERGLOW_BASE_MS +
                                          ((uint32_t)SPHERE_AFTERGLOW_EXTRA_MS * s_session_deep_max) / 1000u);
        s_session_deep_max   = 0u;
    }
}

/* =============================================================================
 * 5. 对外公开控制 API 实现
 * ============================================================================= */

/**
 * @brief  初始化四层球面灯光引擎
 * @param  无
 * @retval 无
 */
void APP_LightEngine_Init(void)
{
    APP_SphereCfg_Init();

    s_global_state       = (uint8_t)LIGHT_GLOBAL_STANDBY;
    s_curr_base_q8.r     = 40 * 256;
    s_curr_base_q8.g     = 40 * 256;
    s_curr_base_q8.b     = 40 * 256;
    s_recover_elapsed_ms = 0u;
    s_recover_total_ms   = SPHERE_AFTERGLOW_BASE_MS;
    s_session_deep_max   = 0u;

    memset(s_zones,   0, sizeof(s_zones));
    memset(s_ripples, 0, sizeof(s_ripples));
    s_guard_ms       = 0u;
    s_guard_delta    = 0u;
    s_last_fsr_frame = 0u;
    s_focus_zone     = 0u;

    memset(&s_trad_fx, 0, sizeof(s_trad_fx));
    APP_TradFx_SetDefaultBreath(&s_trad_fx);

#if APP_CFG_ENABLE_DEBUG_WATCH
    s_sim_div_cnt  = 0u;
    memset(&g_light_debug, 0, sizeof(g_light_debug));
    g_light_sim_en = 0u;
    memset((void *)g_light_sim_p, 0, sizeof(g_light_sim_p));
#endif
}

/**
 * @brief  50Hz (每 20ms) 引擎主步进与四层流式像素合成
 * @param  无
 * @retval 无
 */
void APP_LightEngine_Tick20ms(void)
{
    /* 0. 推进全局涟漪保护计时 */
    if (s_guard_ms > SPHERE_RENDER_DT_MS) {
        s_guard_ms = (uint16_t)(s_guard_ms - SPHERE_RENDER_DT_MS);
    } else {
        s_guard_ms = 0u;
    }

    /* 1. 同步 100ms 压感逻辑节拍 */
#if APP_CFG_ENABLE_DEBUG_WATCH
    if (g_light_sim_en != 0u) {
        s_sim_div_cnt++;
        if (s_sim_div_cnt >= 5u) { /* 5 × 20ms = 100ms */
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

    /* 2. 第 1 层：推进后台传统模式，并更新全局底色 curr_base */
    APP_Rgb8_t standby_rgb;
    APP_Rgb8_t curr_base;
    APP_TradFx_Step(&s_trad_fx, SPHERE_RENDER_DT_MS, &standby_rgb);

    uint16_t max_p = 0u;
    if (s_global_state == (uint8_t)LIGHT_GLOBAL_ACTIVE) {
        for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
            if (s_zones[z].pressure > max_p) {
                max_p = s_zones[z].pressure;
            }
        }
        APP_Rgb8_t tgt_base;
        uint16_t bg_min_q8 = (uint16_t)(((uint32_t)g_light_tuning.bg_scale_min_pm * 256u + 500u) / 1000u);
        uint16_t bg_max_q8 = (uint16_t)(((uint32_t)g_light_tuning.bg_scale_max_pm * 256u + 500u) / 1000u);
        APP_Color_PressureToBaseRgb(max_p, bg_min_q8, bg_max_q8, &tgt_base);
        RgbQ8Follow(&s_curr_base_q8, &tgt_base, g_light_tuning.base_follow_q8);
        RgbQ8ToRgb8(&s_curr_base_q8, &curr_base);
    } else if (s_global_state == (uint8_t)LIGHT_GLOBAL_RECOVERING) {
        s_recover_elapsed_ms = (uint16_t)(s_recover_elapsed_ms + SPHERE_RENDER_DT_MS);
        uint16_t prog_q8 = (s_recover_total_ms > 0u)
                           ? (uint16_t)(((uint32_t)s_recover_elapsed_ms * 256u) / s_recover_total_ms)
                           : 256u;
        if (prog_q8 >= 256u) {
            prog_q8        = 256u;
            s_global_state = (uint8_t)LIGHT_GLOBAL_STANDBY;
        }
        APP_Color_LerpRgb8(&s_recover_start_rgb, &standby_rgb, prog_q8, &curr_base);
        Rgb8ToRgbQ8(&curr_base, &s_curr_base_q8);
    } else {
        RgbQ8Follow(&s_curr_base_q8, &standby_rgb, g_light_tuning.base_follow_q8);
        RgbQ8ToRgb8(&s_curr_base_q8, &curr_base);
    }

    /* 3. 第 2 层：推进 10 光区局部泛白与独立余光，收集活跃光区列表加速像素合成 */
    uint8_t    act_zones[SPHERE_ZONES];
    APP_Rgb8_t act_zone_rgb[SPHERE_ZONES];
    uint8_t    act_zone_cnt = 0u;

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
            int32_t wt = (int32_t)g_light_tuning.zone_white_target;
            APP_Rgb8_t tgt_z;
            tgt_z.r = ClampU8((int32_t)curr_base.r + ((wt - (int32_t)curr_base.r) * (int32_t)mix_pm) / 1000);
            tgt_z.g = ClampU8((int32_t)curr_base.g + ((wt - (int32_t)curr_base.g) * (int32_t)mix_pm) / 1000);
            tgt_z.b = ClampU8((int32_t)curr_base.b + ((wt - (int32_t)curr_base.b) * (int32_t)mix_pm) / 1000);
            RgbQ8Follow(&zn->color_q8, &tgt_z, g_light_tuning.zone_follow_q8);
            RgbQ8ToRgb8(&zn->color_q8, &act_zone_rgb[act_zone_cnt]);
            act_zones[act_zone_cnt++] = z;
        } else {
            /* LIGHT_ZONE_RECOVERING：始终向此刻实时 curr_base 过渡，兼顾单指/全部松手 */
            zn->elapsed_ms = (uint16_t)(zn->elapsed_ms + SPHERE_RENDER_DT_MS);
            uint16_t prog_q8 = (zn->total_ms > 0u)
                               ? (uint16_t)(((uint32_t)zn->elapsed_ms * 256u) / zn->total_ms)
                               : 256u;
            if (prog_q8 >= 256u) {
                zn->state = (uint8_t)LIGHT_ZONE_IDLE;
                continue;
            }
            APP_Rgb8_t z_rgb;
            APP_Color_LerpRgb8(&zn->release_rgb, &curr_base, prog_q8, &z_rgb);
            Rgb8ToRgbQ8(&z_rgb, &zn->color_q8);
            act_zone_rgb[act_zone_cnt] = z_rgb;
            act_zones[act_zone_cnt++]  = z;
        }
    }

    /* 4. 第 3 层：推进 8 槽涟漪半径与寿命，计算尾段 Smoothstep 缓出包络 */
    uint8_t  act_rips[SPHERE_RIPPLE_MAX_SLOTS];
    uint16_t act_rip_env[SPHERE_RIPPLE_MAX_SLOTS];
    uint8_t  act_rip_cnt = 0u;

    for (uint8_t i = 0u; i < SPHERE_RIPPLE_MAX_SLOTS; i++) {
        Engine_Ripple_t *r = &s_ripples[i];
        if (!r->active) {
            continue;
        }
        r->radius_q8 += (uint32_t)r->speed_q8;
        r->life_q16  -= r->decay_q16;
        if (r->life_q16 <= (int32_t)SPHERE_RIPPLE_LIFE_EPS_Q16) {
            r->active = false;
            continue;
        }

        /* 最后 40% 寿命执行 Smoothstep S 曲线缓出: fade^2 * (3 - 2*fade) */
        uint32_t smooth_q8 = 256u;
        if (r->life_q16 < (int32_t)SPHERE_RIPPLE_FADE_TAIL_Q16) {
            uint32_t fade_q8 = ((uint32_t)r->life_q16 * 256u) / SPHERE_RIPPLE_FADE_TAIL_Q16;
            smooth_q8        = (fade_q8 * fade_q8 * (768u - 2u * fade_q8)) >> 16;
        }
        act_rip_env[act_rip_cnt] = (uint16_t)(((uint32_t)r->init_env_q8 * smooth_q8) >> 8);
        act_rips[act_rip_cnt++]  = i;
    }

    /* 5. 第 4 层：流式逐灯珠合成 (无 450B canvas 额外开销) 并按输出模式提交 DMA */
    uint8_t  out_mode   = g_light_tuning.output_mode;
    uint16_t render_cnt = (out_mode == SPHERE_OUT_FULL_150) ? SPHERE_LEDS : SPHERE_PEEK_COUNT;
    uint8_t  auto_col   = (uint8_t)(g_zone_center_led[s_focus_zone] / SPHERE_ROWS);

    if (out_mode != SPHERE_OUT_FULL_150) {
        BSP_WS2812_ClearAll();
    }

    for (uint16_t k = 0u; k < render_cnt; k++) {
        uint16_t logic_idx;
        uint16_t phys_idx;

        if (out_mode == SPHERE_OUT_FULL_150) {
            logic_idx = k;
            phys_idx  = APP_SphereCfg_LogicToPhys(logic_idx);
        } else if (out_mode == SPHERE_OUT_PEEK_10) {
            logic_idx = g_peek_logic_idx[k];
            if (logic_idx >= SPHERE_LEDS) {
                logic_idx = 0u;
            }
            phys_idx = k;
        } else {
            /* SPHERE_OUT_AUTO_COL10：自动映射最近受压光区所在列的 10 颗灯到物理 0~9 */
            logic_idx = (uint16_t)auto_col * SPHERE_ROWS + k;
            phys_idx  = k;
        }

        /* 5.1 第 1 层基础色 */
        int32_t cr = (int32_t)curr_base.r;
        int32_t cg = (int32_t)curr_base.g;
        int32_t cb = (int32_t)curr_base.b;

        /* 5.2 第 2 层叠加活跃光区局部泛白/余光 (按 Flash 径向权重表平滑混合) */
        for (uint8_t a = 0u; a < act_zone_cnt; a++) {
            uint8_t w = g_zone_weight_lut[act_zones[a]][logic_idx];
            if (w == 0u) {
                continue;
            }
            int32_t inv = 255 - (int32_t)w;
            cr = (cr * inv + (int32_t)act_zone_rgb[a].r * (int32_t)w + 127) / 255;
            cg = (cg * inv + (int32_t)act_zone_rgb[a].g * (int32_t)w + 127) / 255;
            cb = (cb * inv + (int32_t)act_zone_rgb[a].b * (int32_t)w + 127) / 255;
        }

        /* 5.3 第 3 层叠加所有活跃球面涟漪波峰 (交叉直接相加饱和限幅，向 255 纯白提拉) */
        if (act_rip_cnt > 0u) {
            uint32_t w_rip_sum_q8 = 0u;
            for (uint8_t a = 0u; a < act_rip_cnt; a++) {
                const Engine_Ripple_t *r = &s_ripples[act_rips[a]];
                uint32_t d_q8    = ((uint32_t)g_zone_dist_lut[r->origin][logic_idx]) << 8;
                uint32_t diff_q8 = (d_q8 >= r->radius_q8) ? (d_q8 - r->radius_q8) : (r->radius_q8 - d_q8);
                if (diff_q8 < (uint32_t)r->width_q8) {
                    uint32_t u_q8   = (diff_q8 << 8) / (uint32_t)r->width_q8;
                    uint32_t win_q8 = 256u - ((u_q8 * u_q8) >> 8); /* 1 - u^2 抛物线窗 */
                    w_rip_sum_q8   += (win_q8 * (uint32_t)act_rip_env[a]) >> 8;
                }
            }
            if (w_rip_sum_q8 > 0u) {
                if (w_rip_sum_q8 > 256u) {
                    w_rip_sum_q8 = 256u;
                }
                cr += ((255 - cr) * (int32_t)w_rip_sum_q8) >> 8;
                cg += ((255 - cg) * (int32_t)w_rip_sum_q8) >> 8;
                cb += ((255 - cb) * (int32_t)w_rip_sum_q8) >> 8;
            }
        }

        /* 5.4 第 4 层终审钳位 -> 乘以所在行绝对亮度硬上限 -> 写入 WS2812B 显存 */
        uint8_t out_r = ClampU8(cr);
        uint8_t out_g = ClampU8(cg);
        uint8_t out_b = ClampU8(cb);

        if (g_light_tuning.enable_row_cap != 0u) {
            uint8_t cap = g_row_bri_limit[logic_idx % SPHERE_ROWS];
            out_r = ScaleByRowCap(out_r, cap);
            out_g = ScaleByRowCap(out_g, cap);
            out_b = ScaleByRowCap(out_b, cap);
        }

        BSP_WS2812_SetPixel(phys_idx, out_r, out_g, out_b);
    }

    (void)BSP_WS2812_Refresh();

#if APP_CFG_ENABLE_DEBUG_WATCH
    /* 6. 更新 Keil Watch 实时状态看板 */
    g_light_debug.global_state    = s_global_state;
    g_light_debug.trad_mode       = s_trad_fx.mode;
    g_light_debug.trad_remain_s   = (uint16_t)(s_trad_fx.remain_ms / 1000u);
    g_light_debug.max_pressure    = max_p;
    g_light_debug.active_ripples  = act_rip_cnt;
    g_light_debug.guard_remain_ms = s_guard_ms;
    g_light_debug.focus_zone      = s_focus_zone;
    g_light_debug.curr_base_rgb   = curr_base;
    for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
        g_light_debug.zone_states[z] = s_zones[z].state;
    }
#endif
}

/**
 * @brief  获取当前引擎运行状态只读快照
 * @param  out: 输出状态结构体指针
 * @retval 无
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
 * @brief  设置单色常亮模式 (0x10)
 * @param  color     : 目标 RGB
 * @param  bri_pct   : 亮度 (0 ~ 100)
 * @param  duration_s: 持续时长 (秒)
 * @param  fade_ms   : 过渡时长 (ms)
 * @retval 无
 */
void APP_LightEngine_SetSolid(APP_Rgb8_t color, uint8_t bri_pct,
                              uint16_t duration_s, uint16_t fade_ms)
{
    taskENTER_CRITICAL();
    APP_TradFx_SetSolid(&s_trad_fx, color, bri_pct, duration_s, fade_ms);
    taskEXIT_CRITICAL();
}

/**
 * @brief  设置单色呼吸模式 (0x11)
 * @param  color      : 目标 RGB
 * @param  bri_min_pct: 最低亮度 (0 ~ 100)
 * @param  bri_max_pct: 最高亮度 (0 ~ 100)
 * @param  period_ms  : 呼吸周期 (ms)
 * @param  duration_s : 持续时长 (秒)
 * @retval 无
 */
void APP_LightEngine_SetBreath(APP_Rgb8_t color, uint8_t bri_min_pct, uint8_t bri_max_pct,
                               uint16_t period_ms, uint16_t duration_s)
{
    taskENTER_CRITICAL();
    APP_TradFx_SetBreath(&s_trad_fx, color, bri_min_pct, bri_max_pct, period_ms, duration_s);
    taskEXIT_CRITICAL();
}

/**
 * @brief  设置多色变幻模式 (0x12)
 * @param  colors    : 颜色数组指针
 * @param  count     : 颜色数 (2 ~ 16)
 * @param  sub_mode  : 子模式 (0 ~ 2)
 * @param  bri_pct   : 整体亮度 (0 ~ 100)
 * @param  step_ms   : 单色周期 (ms)
 * @param  duration_s: 持续时长 (秒)
 * @retval true-成功; false-参数非法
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
 * @brief  执行模式快捷控制动作 (0x13)
 * @param  action : 0=熄灯待机, 1=恢复默认白色呼吸, 2=立即结束余光回到待机
 * @param  fade_ms: 渐变过渡时长 (ms)
 * @retval true-成功; false-无效动作码
 */
bool APP_LightEngine_QuickAction(uint8_t action, uint16_t fade_ms)
{
    if (action > 2u) {
        return false;
    }

    taskENTER_CRITICAL();
    if (action == 0u) {
        APP_TradFx_SetOff(&s_trad_fx, fade_ms);
    } else if (action == 1u) {
        APP_TradFx_SetDefaultBreath(&s_trad_fx);
    } else {
        /* 立即结束所有余光与涟漪，平滑回归当前待机模式 */
        s_global_state = (uint8_t)LIGHT_GLOBAL_STANDBY;
        for (uint8_t z = 0u; z < SPHERE_ZONES; z++) {
            s_zones[z].state = (uint8_t)LIGHT_ZONE_IDLE;
            s_zones[z].deep  = 0u;
        }
        memset(s_ripples, 0, sizeof(s_ripples));
    }
    taskEXIT_CRITICAL();
    return true;
}
