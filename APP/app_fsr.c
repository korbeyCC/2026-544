/**
 * @file    app_fsr.c
 * @brief   2026-544 10 路薄膜压感非阻塞扫描、双型号克数反算、归一化与事件缓存实现
 * @details 采样与换算流程：
 *          1. 每 5ms 采集已稳定选通通道 (4 次 ADC 均值)，立即互斥切换至下一通道留足 RC 建立时间；
 *          2. 每 50ms 完成一轮 10 路全扫，连续 2 轮滑动平均后按 100ms (10Hz) 产出稳定帧；
 *          3. 由真实分压公式 R_total = 10000 * (4095 - adc) / adc 反算电阻与电导 G(uS)，
 *             再按官方规格书分段曲线表查表线性插值出物理压力克数 F(g)，扣除静态零点克数，
 *             统一按目标满格力 (默认 2000g) 归一化为 0~1000，实现 RP-C30-ST 与 RF-C18.3-ST 手感对齐。
 */

#include "app_fsr.h"
#include "app_main.h"
#include "app_sphere_lut.h"
#if PLUG_ENABLE_STORAGE
    #include "app_Data.h"
#endif
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* =============================================================================
 * 1. 内部常量与官方规格书电导-压力查表 (零 powf 大库依赖，高精度分段线性插值)
 * ============================================================================= */
#define FSR_ADC_SAMPLES_PER_CH 4u      /* 每通道单轮采样均值次数 */
#define FSR_SWEEPS_PER_FRAME   2u      /* 2 轮 × 50ms = 100ms 输出一帧 */
#define FSR_TARE_SWEEPS        2u      /* 自动归零累计扫描轮数 (100ms) */
#define FSR_ADC_CLAMP_HIGH     4060u   /* 分压反算防除零上限 (~3.27V) */
#define FSR_ADC_NOISE_FLOOR    8u      /* 去零偏后的微小底噪死区 (~6.4mV) */
#define FSR_RES_OPEN_OHM       999999u /* 开路电阻显示标记 (Ω) */
#define FSR_RES_MIN_OHM        50u     /* 扣除模拟开关内阻后的最小下限 (Ω) */
#define FSR_FORCE_MAX_CLAMP_G  25000u  /* 物理克数输出饱和上限 (25kg) */

/**
 * @brief 电导(uS = 10^6 / R_ohm) -> 压力克数(g) 曲线锚点
 */
typedef struct
{
    uint32_t g_us;    /* 传感器电导 (微西门子, 1000 uS = 1 mS = 1/1kΩ) */
    uint16_t force_g; /* 对应物理压力 (g) */
} Fsr_CurvePoint_t;

/* RP-C30-ST (20g~20kg) 曲线表：由规格书第 2 页右图 1/R@F 红色实测曲线像素扫描精确提取 */
static const Fsr_CurvePoint_t s_rpc30_lut[] = {
    {0u, 0u},        /* 开路 */
    {5u, 20u},       /* 200  kΩ -> 20g (首页标定触发力) */
    {13u, 200u},     /* 76.9 kΩ -> 200g */
    {46u, 400u},     /* 21.7 kΩ -> 400g */
    {85u, 600u},     /* 11.8 kΩ -> 600g */
    {110u, 800u},    /* 9.09 kΩ -> 800g */
    {136u, 1000u},   /* 7.35 kΩ -> 1000g */
    {182u, 1500u},   /* 5.49 kΩ -> 1500g */
    {214u, 2000u},   /* 4.67 kΩ -> 2000g */
    {299u, 3000u},   /* 3.34 kΩ -> 3000g */
    {367u, 4000u},   /* 2.72 kΩ -> 4000g */
    {481u, 6000u},   /* 2.08 kΩ -> 6000g */
    {589u, 8000u},   /* 1.70 kΩ -> 8000g */
    {696u, 10000u},  /* 1.44 kΩ -> 10000g */
    {890u, 15000u},  /* 1.12 kΩ -> 15000g */
    {1000u, 20000u}, /* 1.00 kΩ -> 20000g */
};

/* RF-C18.3-ST (20g~6kg+) 曲线表：严格按规格书拟合公式 R(kΩ) = 153.1 * F^(-0.69) (R^2=0.997) 精确四舍五入生成 */
static const Fsr_CurvePoint_t s_rfc18_lut[] = {
    {0u, 0u},       /* 开路 */
    {5u, 5u},       /* 200 kΩ 起始平滑段 */
    {52u, 20u},     /* 19.38kΩ -> 20g */
    {97u, 50u},     /* 10.30kΩ -> 50g */
    {157u, 100u},   /* 6.38 kΩ -> 100g */
    {253u, 200u},   /* 3.96 kΩ -> 200g */
    {334u, 300u},   /* 2.99 kΩ -> 300g */
    {476u, 500u},   /* 2.10 kΩ -> 500g */
    {629u, 750u},   /* 1.59 kΩ -> 750g */
    {767u, 1000u},  /* 1.30 kΩ -> 1000g */
    {1015u, 1500u}, /* 0.985kΩ -> 1500g */
    {1238u, 2000u}, /* 0.808kΩ -> 2000g */
    {1638u, 3000u}, /* 0.611kΩ -> 3000g */
    {1997u, 4000u}, /* 0.501kΩ -> 4000g */
    {2642u, 6000u}, /* 0.378kΩ -> 6000g */
    {3222u, 8000u}, /* 0.310kΩ -> 8000g */
};

#define FSR_ARRAY_LEN(arr) ((uint8_t)(sizeof(arr) / sizeof((arr)[0])))

/* =============================================================================
 * 2. 对外可观测全局变量与内部状态
 * ============================================================================= */
#if APP_CFG_ENABLE_DEBUG_WATCH
APP_FSR_DebugView_t g_fsr_debug;
#endif
APP_FSR_ChConfig_t g_fsr_cfg[APP_FSR_CH_COUNT];
volatile uint16_t g_fsr_mux_ron_ohm = 0u; /* XL14051 模拟开关内阻补偿 (Ω，实测后可在线调整) */
volatile uint8_t g_fsr_tare_cmd     = 0u; /* Watch 窗口写 1 立即重新一键归零 */

/* 供任务间安全拷贝的最新快照与帧序号 */
static APP_FSR_Snapshot_t s_snapshot;
static uint32_t s_scan_frame_cnt = 0u;

/* 本地 64 条事件环形队列 (支持 0x22 缓存拉取与 0x21 主动推送独立双游标) */
static APP_FSR_Event_t s_evt_ring[APP_FSR_EVENT_QUEUE_SIZE];
static uint8_t s_evt_head         = 0u;
static uint8_t s_evt_tail         = 0u;
static uint8_t s_evt_count        = 0u;
static uint8_t s_evt_push_tail    = 0u;
static uint8_t s_evt_push_cnt     = 0u;
static uint8_t s_evt_drop_cnt     = 0u;
static bool s_evt_enable          = false; /* 默认关闭上报与缓存，待 0x20 mode=1 开启 */
static uint16_t s_report_deadzone = APP_FSR_DEFAULT_DEADZONE;
static uint16_t s_last_reported[APP_FSR_CH_COUNT];

/* 内部任务声明 */
static void APP_FSR_Task(void *pvParameters);

/* =============================================================================
 * 3. 物理量反算与曲线插值核心函数
 * ============================================================================= */

/**
 * @brief  根据原始 ADC 值按板载 10kΩ 下拉分压电路反算传感器电阻 (Ω)
 * @param  adc_raw: 12 位原始 ADC 码值 (0 ~ 4095)
 * @retval 反算得到的压感电阻 (Ω); 开路返回 FSR_RES_OPEN_OHM
 */
static uint32_t Fsr_AdcToResOhm(uint16_t adc_raw)
{
    if (adc_raw == 0u) {
        return FSR_RES_OPEN_OHM;
    }

    uint16_t adc_c = (adc_raw > FSR_ADC_CLAMP_HIGH) ? FSR_ADC_CLAMP_HIGH : adc_raw;
    uint32_t r_tot = ((uint32_t)BSP_FSR_PULLDOWN_OHM * (uint32_t)(BSP_FSR_ADC_MAX_RAW - adc_c)) / (uint32_t)adc_c;
    uint32_t r_on  = (uint32_t)g_fsr_mux_ron_ohm;

    if (r_tot <= (r_on + FSR_RES_MIN_OHM)) {
        return FSR_RES_MIN_OHM;
    }
    return (r_tot - r_on);
}

/**
 * @brief  在单调递增的电导-压力锚点表中执行分段线性插值 (超尾端按末段斜率外推)
 * @param  g_us : 传感器电导 (微西门子 uS = 10^6 / R_ohm)
 * @param  lut  : 曲线锚点表指针
 * @param  count: 锚点数量 (至少为 2)
 * @retval 换算得到的物理压力克数 (g)
 */
static uint16_t Fsr_LookupForceG(uint32_t g_us, const Fsr_CurvePoint_t *lut, uint8_t count)
{
    if (g_us == 0u || count < 2u) {
        return 0u;
    }

    /* 1. 表内区间分段线性插值 */
    for (uint8_t i = 0u; i < (uint8_t)(count - 1u); i++) {
        if (g_us <= lut[i + 1u].g_us) {
            uint32_t dg = lut[i + 1u].g_us - lut[i].g_us;
            uint32_t df = (uint32_t)(lut[i + 1u].force_g - lut[i].force_g);
            if (dg == 0u) {
                return lut[i + 1u].force_g;
            }
            uint32_t f = (uint32_t)lut[i].force_g + ((g_us - lut[i].g_us) * df + (dg / 2u)) / dg;
            return (uint16_t)((f > FSR_FORCE_MAX_CLAMP_G) ? FSR_FORCE_MAX_CLAMP_G : f);
        }
    }

    /* 2. 超出表尾按末段斜率线性外推并饱和限幅 */
    uint8_t last = (uint8_t)(count - 1u);
    uint32_t dg  = lut[last].g_us - lut[last - 1u].g_us;
    uint32_t df  = (uint32_t)(lut[last].force_g - lut[last - 1u].force_g);
    uint32_t f   = (uint32_t)lut[last].force_g;
    if (dg > 0u) {
        f += ((g_us - lut[last].g_us) * df) / dg;
    }
    return (uint16_t)((f > FSR_FORCE_MAX_CLAMP_G) ? FSR_FORCE_MAX_CLAMP_G : f);
}

/**
 * @brief  根据传感器型号将电阻 (Ω) 换算为绝对物理压力克数 (g)
 * @param  sensor_type: 传感器型号 (APP_FSR_TYPE_RPC30 / APP_FSR_TYPE_RFC18)
 * @param  res_ohm    : 传感器电阻 (Ω)
 * @retval 绝对物理压力克数 (g)
 */
static uint16_t Fsr_ResOhmToForceG(uint8_t sensor_type, uint32_t res_ohm)
{
    if (res_ohm >= FSR_RES_OPEN_OHM) {
        return 0u;
    }

    uint32_t g_us = 1000000u / res_ohm; /* 电导 (uS) */

    if (sensor_type == (uint8_t)APP_FSR_TYPE_RFC18) {
        return Fsr_LookupForceG(g_us, s_rfc18_lut, FSR_ARRAY_LEN(s_rfc18_lut));
    }
    return Fsr_LookupForceG(g_us, s_rpc30_lut, FSR_ARRAY_LEN(s_rpc30_lut));
}

/**
 * @brief  向 64 条本地环形事件队列推入一条压感变化事件 (满则丢弃并累加 drop_cnt)
 * @param  zone_id          : 光区 / 通道号 (0 ~ 9)
 * @param  pressure_permille: 归一化压力值 (0 ~ 1000)
 * @retval 无
 */
static void Fsr_PushEvent(uint8_t zone_id, uint16_t pressure_permille)
{
    uint8_t theta_deg = (zone_id < SPHERE_ZONES) ? g_zone_coords_deg[zone_id].theta_deg : 0u;
    uint16_t phi_deg  = (zone_id < SPHERE_ZONES) ? g_zone_coords_deg[zone_id].phi_deg : 0u;

    taskENTER_CRITICAL();
    if (s_evt_count >= APP_FSR_EVENT_QUEUE_SIZE) {
        if (s_evt_drop_cnt < 255u) {
            s_evt_drop_cnt++;
        }
    } else {
        s_evt_ring[s_evt_head].timestamp_ms      = HAL_GetTick();
        s_evt_ring[s_evt_head].zone_id           = zone_id;
        s_evt_ring[s_evt_head].theta_deg         = theta_deg;
        s_evt_ring[s_evt_head].phi_deg           = phi_deg;
        s_evt_ring[s_evt_head].pressure_permille = pressure_permille;
        s_evt_head                               = (uint8_t)((s_evt_head + 1u) % APP_FSR_EVENT_QUEUE_SIZE);
        s_evt_count++;
        s_evt_push_cnt++;
    }
    taskEXIT_CRITICAL();
}

/**
 * @brief  根据一帧完整的 10 路平均 ADC 数据更新物理克数、归一化值、Debug 看板与事件队列
 * @param  avg_adc: 长度 10 的本帧滑动平均 ADC 数组
 * @retval 无
 */
static void Fsr_ProcessFrame(const uint16_t avg_adc[APP_FSR_CH_COUNT])
{
#if APP_CFG_ENABLE_DEBUG_WATCH
    uint8_t max_ch     = 0u;
    uint16_t max_force = 0u;
    uint16_t max_norm  = 0u;
#endif

    uint16_t local_force[APP_FSR_CH_COUNT];
    uint16_t local_norm[APP_FSR_CH_COUNT];

    for (uint8_t ch = 0u; ch < APP_FSR_CH_COUNT; ch++) {
        const APP_FSR_ChConfig_t *cfg = &g_fsr_cfg[ch];
        uint16_t adc                  = avg_adc[ch];
        uint32_t res                  = FSR_RES_OPEN_OHM;
        uint16_t f_g                  = 0u;
        uint16_t n_p                  = 0u;

        /* 1. 静态零点死区过滤 (滤除开路与微弱噪声抖动) */
        if (adc > (uint16_t)(cfg->adc_min + FSR_ADC_NOISE_FLOOR)) {
            res = Fsr_AdcToResOhm(adc);

            /* 规格书物理曲线模式：先用真实电压反算绝对克数，再减去静态零点预紧克数 */
            uint16_t f_abs = Fsr_ResOhmToForceG(cfg->sensor_type, res);
            uint16_t f_z   = 0u;
            if (cfg->adc_min > FSR_ADC_NOISE_FLOOR) {
                f_z = Fsr_ResOhmToForceG(cfg->sensor_type, Fsr_AdcToResOhm(cfg->adc_min));
            }

            uint32_t f_net = (f_abs > f_z) ? (uint32_t)(f_abs - f_z) : 0u;
            f_net          = (f_net * (uint32_t)cfg->curve_k) / 1000u;
            f_g            = (uint16_t)((f_net > FSR_FORCE_MAX_CLAMP_G) ? FSR_FORCE_MAX_CLAMP_G : f_net);

            uint16_t f_max = (cfg->force_max_g > 0u) ? cfg->force_max_g : APP_FSR_DEFAULT_FORCE_MAX_G;
            uint32_t val   = ((uint32_t)f_g * APP_FSR_NORM_MAX) / (uint32_t)f_max;
            n_p            = (uint16_t)((val > APP_FSR_NORM_MAX) ? APP_FSR_NORM_MAX : val);
        }

        local_force[ch] = f_g;
        local_norm[ch]  = n_p;

#if APP_CFG_ENABLE_DEBUG_WATCH
        /* 2. 更新 Keil Debug 观测结构 */
        uint16_t mv                   = (uint16_t)(((uint32_t)adc * BSP_FSR_VREF_MV) / BSP_FSR_ADC_MAX_RAW);
        g_fsr_debug.adc_raw[ch]       = adc;
        g_fsr_debug.adc_zero[ch]      = cfg->adc_min;
        g_fsr_debug.voltage_mv[ch]    = mv;
        g_fsr_debug.res_ohm[ch]       = res;
        g_fsr_debug.force_g[ch]       = f_g;
        g_fsr_debug.norm_permille[ch] = n_p;
        g_fsr_debug.norm_f[ch]        = (float)n_p * 0.001f;

        if (n_p > max_norm || (n_p == max_norm && f_g > max_force)) {
            max_norm  = n_p;
            max_force = f_g;
            max_ch    = ch;
        }
#endif

        /* 3. 判定压感变化死区与 0<->非0 边沿，仅在 0x20 开启态写入本地 64 条事件缓存 */
        if (s_evt_enable) {
            uint16_t prev = s_last_reported[ch];
            uint16_t diff = (n_p >= prev) ? (uint16_t)(n_p - prev) : (uint16_t)(prev - n_p);
            bool edge     = ((prev == 0u && n_p > 0u) || (prev > 0u && n_p == 0u));
            if (edge || diff >= s_report_deadzone) {
                s_last_reported[ch] = n_p;
                Fsr_PushEvent(ch, n_p);
            }
        }
    }

    s_scan_frame_cnt++;

#if APP_CFG_ENABLE_DEBUG_WATCH
    g_fsr_debug.max_ch            = max_ch;
    g_fsr_debug.in1_pin_of_max    = BSP_FSR_GetIn1Pin(max_ch);
    g_fsr_debug.max_force_g       = max_force;
    g_fsr_debug.max_norm_permille = max_norm;
    g_fsr_debug.scan_frame_cnt    = s_scan_frame_cnt;
#endif

    /* 4. 原子更新线程安全只读快照 */
    taskENTER_CRITICAL();
    memcpy(s_snapshot.adc_raw, avg_adc, sizeof(s_snapshot.adc_raw));
    memcpy(s_snapshot.force_g, local_force, sizeof(s_snapshot.force_g));
    memcpy(s_snapshot.norm_permille, local_norm, sizeof(s_snapshot.norm_permille));
    s_snapshot.frame_cnt = s_scan_frame_cnt;
    taskEXIT_CRITICAL();
}

/* =============================================================================
 * 4. 对外公开 API 实现
 * ============================================================================= */

/**
 * @brief  初始化 10 路压感配置、事件缓存并创建 5ms 非阻塞扫描任务
 * @param  无
 * @retval 无
 */
void APP_FSR_Init(void)
{
#if APP_CFG_ENABLE_DEBUG_WATCH
    memset(&g_fsr_debug, 0, sizeof(g_fsr_debug));
#endif
    memset(&s_snapshot, 0, sizeof(s_snapshot));
    memset(s_evt_ring, 0, sizeof(s_evt_ring));
    memset(s_last_reported, 0, sizeof(s_last_reported));
    s_scan_frame_cnt = 0u;

#if PLUG_ENABLE_STORAGE
    /* 从 Flash 持久化配置恢复 10 路光区参数；若未标定静态零点则上电自动去皮 */
    bool has_saved_zero = false;
    for (uint8_t ch = 0u; ch < APP_FSR_CH_COUNT; ch++) {
        g_fsr_cfg[ch] = app_data.zone_cfg[ch];
        if (g_fsr_cfg[ch].adc_min > 0u) {
            has_saved_zero = true;
        }
    }
    g_fsr_tare_cmd = has_saved_zero ? 0u : 1u;
#else
    /* 初始化 10 路默认配置：ch 0~6 默认大圆片 RP-C30-ST，ch 7~9 默认短尾褐片 RF-C18.3-ST */
    for (uint8_t ch = 0u; ch < APP_FSR_CH_COUNT; ch++) {
        g_fsr_cfg[ch].sensor_type = (ch < 7u) ? (uint8_t)APP_FSR_TYPE_RPC30 : (uint8_t)APP_FSR_TYPE_RFC18;
        g_fsr_cfg[ch].reserved    = 0u;
        g_fsr_cfg[ch].adc_min     = 0u;
        g_fsr_cfg[ch].force_max_g = APP_FSR_DEFAULT_FORCE_MAX_G;
        g_fsr_cfg[ch].curve_k     = (ch < 7u) ? APP_FSR_DEFAULT_CURVE_K_RPC30 : APP_FSR_DEFAULT_CURVE_K_RFC18;
    }
    g_fsr_tare_cmd = 1u; /* 上电启动后自动执行一次 10 路静态归零去皮 */
#endif

    s_evt_head        = 0u;
    s_evt_tail        = 0u;
    s_evt_count       = 0u;
    s_evt_push_tail   = 0u;
    s_evt_push_cnt    = 0u;
    s_evt_drop_cnt    = 0u;
    s_evt_enable      = false;
    s_report_deadzone = APP_FSR_DEFAULT_DEADZONE;

    xTaskCreate(APP_FSR_Task,
                "APP_FSR",
                APP_CFG_STACK_FSR,
                NULL,
                APP_CFG_PRIO_FSR,
                NULL);
}

/**
 * @brief  触发一次 10 路静态零点自动归零 (非阻塞)
 * @param  无
 * @retval 无
 */
void APP_FSR_RequestTare(void)
{
    g_fsr_tare_cmd = 1u;
}

/**
 * @brief  线程安全地获取最新一帧 10 路压感快照
 * @param  out: 输出快照结构体指针
 * @retval 无
 */
void APP_FSR_GetSnapshot(APP_FSR_Snapshot_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    memcpy(out, &s_snapshot, sizeof(APP_FSR_Snapshot_t));
    taskEXIT_CRITICAL();
}

/**
 * @brief  设置压感变化事件的死区判定阈值 (千分比)
 * @param  deadzone_permille: 死区阈值 (1 ~ 500)
 * @retval 无
 */
void APP_FSR_SetReportDeadzone(uint16_t deadzone_permille)
{
    if (deadzone_permille < 1u) {
        deadzone_permille = 1u;
    } else if (deadzone_permille > 500u) {
        deadzone_permille = 500u;
    }
    s_report_deadzone = deadzone_permille;
}

/**
 * @brief  开关压感变化事件采集 (对应协议 0x20)
 * @param  enable: true-开启采集写入缓存; false-暂停写入缓存
 * @retval 无
 */
void APP_FSR_SetEventEnable(bool enable)
{
    taskENTER_CRITICAL();
    if (enable && !s_evt_enable) {
        /* 由关闭切为开启时对齐当前基准值，避免瞬间误报历史静态差值 */
        memcpy(s_last_reported, s_snapshot.norm_permille, sizeof(s_last_reported));
    }
    s_evt_enable = enable;
    taskEXIT_CRITICAL();
}

/**
 * @brief  从本地 64 条环形缓存中批量读取压感变化事件 (供 0x22 拉取接口使用)
 * @param  out_buf   : 输出事件数组指针
 * @param  max_cnt   : 本次最多读取条数
 * @param  clear_read: true-读取后弹出; false-仅预览不清除
 * @retval 实际读取到的事件条数
 */
uint8_t APP_FSR_EventReadBatch(APP_FSR_Event_t *out_buf, uint8_t max_cnt, bool clear_read)
{
    if (out_buf == NULL || max_cnt == 0u) {
        return 0u;
    }

    uint8_t read_cnt = 0u;

    taskENTER_CRITICAL();
    uint8_t idx = s_evt_tail;
    while (read_cnt < max_cnt && read_cnt < s_evt_count) {
        out_buf[read_cnt] = s_evt_ring[idx];
        idx               = (uint8_t)((idx + 1u) % APP_FSR_EVENT_QUEUE_SIZE);
        read_cnt++;
    }
    if (clear_read && read_cnt > 0u) {
        s_evt_tail  = idx;
        s_evt_count = (uint8_t)(s_evt_count - read_cnt);
        if (s_evt_push_cnt > s_evt_count) {
            /* 推送游标若落在已弹出区间，同步追齐到新队尾 */
            s_evt_push_tail = s_evt_tail;
            s_evt_push_cnt  = s_evt_count;
        }
        if (s_evt_count == 0u) {
            s_evt_drop_cnt = 0u;
        }
    }
    taskEXIT_CRITICAL();

    return read_cnt;
}

/**
 * @brief  独立游标读取尚未主动推送的新压感事件 (供 0x21 推送使用，不影响 0x22 本地缓存)
 * @param  out_buf: 输出事件数组指针
 * @param  max_cnt: 本次最多读取条数
 * @retval 实际读取到的待推送事件条数
 */
uint8_t APP_FSR_EventReadForPush(APP_FSR_Event_t *out_buf, uint8_t max_cnt)
{
    if (out_buf == NULL || max_cnt == 0u) {
        return 0u;
    }

    uint8_t read_cnt = 0u;

    taskENTER_CRITICAL();
    uint8_t idx = s_evt_push_tail;
    while (read_cnt < max_cnt && read_cnt < s_evt_push_cnt) {
        out_buf[read_cnt] = s_evt_ring[idx];
        idx               = (uint8_t)((idx + 1u) % APP_FSR_EVENT_QUEUE_SIZE);
        read_cnt++;
    }
    if (read_cnt > 0u) {
        s_evt_push_tail = idx;
        s_evt_push_cnt  = (uint8_t)(s_evt_push_cnt - read_cnt);
    }
    taskEXIT_CRITICAL();

    return read_cnt;
}

/**
 * @brief  获取本地压感事件缓存当前未读条数
 * @param  无
 * @retval 未读条数 (0 ~ 64)
 */
uint8_t APP_FSR_GetEventCount(void)
{
    uint8_t cnt;
    taskENTER_CRITICAL();
    cnt = s_evt_count;
    taskEXIT_CRITICAL();
    return cnt;
}

/**
 * @brief  获取自上次清空以来因缓存满丢弃的事件条数
 * @param  无
 * @retval 丢弃计数 (0 ~ 255)
 */
uint8_t APP_FSR_GetDropCount(void)
{
    uint8_t cnt;
    taskENTER_CRITICAL();
    cnt = s_evt_drop_cnt;
    taskEXIT_CRITICAL();
    return cnt;
}

/**
 * @brief  清空本地压感事件缓存并复位丢弃计数
 * @param  无
 * @retval 无
 */
void APP_FSR_ClearEvents(void)
{
    taskENTER_CRITICAL();
    s_evt_head      = 0u;
    s_evt_tail      = 0u;
    s_evt_count     = 0u;
    s_evt_push_tail = 0u;
    s_evt_push_cnt  = 0u;
    s_evt_drop_cnt  = 0u;
    taskEXIT_CRITICAL();
}

/* =============================================================================
 * 5. FreeRTOS 5ms 分时非阻塞扫描任务
 * ============================================================================= */

/**
 * @brief  10 路压感非阻塞分时扫描任务 (每 5ms 采 1 路并切下 1 路，每 100ms 产出 1 帧)
 * @param  pvParameters: 未使用
 * @retval 无
 */
static void APP_FSR_Task(void *pvParameters)
{
    (void)pvParameters;

    uint8_t cur_ch      = 0u;
    uint8_t sweep_idx   = 0u;
    bool tare_active    = false;
    uint8_t tare_sweeps = 0u;
    uint32_t sum_adc[APP_FSR_CH_COUNT];
    uint16_t frame_adc[APP_FSR_CH_COUNT];
    uint32_t tare_sum[APP_FSR_CH_COUNT];

    memset(sum_adc, 0, sizeof(sum_adc));
    memset(frame_adc, 0, sizeof(frame_adc));
    memset(tare_sum, 0, sizeof(tare_sum));

    /* 预先选通通道 0，等待第一个 5ms RC 建立时间后再采通道 0 */
    (void)BSP_FSR_MuxSelect(0u);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CFG_FSR_SCAN_PERIOD_MS));

        /* 1. 采集当前已稳定 5ms 的通道 (4 次均值) */
        uint16_t raw = BSP_FSR_ADC_ReadAvg(FSR_ADC_SAMPLES_PER_CH);

        /* 2. 立即切至下一个通道，利用下个 5ms 睡眠窗口完成 10K+100nF RC 建立 */
        uint8_t next_ch = (uint8_t)((cur_ch + 1u) % APP_FSR_CH_COUNT);
        (void)BSP_FSR_MuxSelect(next_ch);

        /* 3. 响应外部归零请求 (在系统稳定且对齐到通道 0 起点时启动，确保每路都采满完整轮数) */
        if (cur_ch == 0u && g_fsr_tare_cmd != 0u && APP_Startup_IsReady() && !tare_active) {
            tare_active = true;
            tare_sweeps = 0u;
            memset(tare_sum, 0, sizeof(tare_sum));
        }

        if (tare_active) {
            tare_sum[cur_ch] += (uint32_t)raw;
        } else {
            sum_adc[cur_ch] += (uint32_t)raw;
        }

        /* 4. 每采完第 9 通道表示完成一轮 10 路 (50ms) 扫描 */
        if (cur_ch == (uint8_t)(APP_FSR_CH_COUNT - 1u)) {
            if (tare_active) {
                tare_sweeps++;
                if (tare_sweeps >= FSR_TARE_SWEEPS) {
                    for (uint8_t i = 0u; i < APP_FSR_CH_COUNT; i++) {
                        g_fsr_cfg[i].adc_min = (uint16_t)(tare_sum[i] / FSR_TARE_SWEEPS);
#if APP_CFG_ENABLE_DEBUG_WATCH
                        g_fsr_debug.adc_zero[i] = g_fsr_cfg[i].adc_min;
#endif
                    }
                    tare_active    = false;
                    g_fsr_tare_cmd = 0u;
                    sweep_idx      = 0u;
                    memset(sum_adc, 0, sizeof(sum_adc));
                }
            } else {
                sweep_idx++;
                if (sweep_idx >= FSR_SWEEPS_PER_FRAME) {
                    for (uint8_t i = 0u; i < APP_FSR_CH_COUNT; i++) {
                        frame_adc[i] = (uint16_t)((sum_adc[i] + (FSR_SWEEPS_PER_FRAME / 2u)) / FSR_SWEEPS_PER_FRAME);
                        sum_adc[i]   = 0u;
                    }
                    sweep_idx = 0u;
                    Fsr_ProcessFrame(frame_adc);
                }
            }
        }

        cur_ch = next_ch;
    }
}
