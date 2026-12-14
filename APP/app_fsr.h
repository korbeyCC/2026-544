/**
 * @file    app_fsr.h
 * @brief   2026-544 10 路薄膜压感非阻塞扫描、双型号克数反算、归一化与事件缓存模块
 * @details 支持在 Keil Debug Watch 窗口直接监控以下全局变量实时观察与调参：
 *          - g_fsr_debug       : 10 路实时 ADC / 电压(mV) / 电阻(Ω) / 压力克数(g) / 归一化(0~1000 & float)
 *          - g_fsr_cfg[10]     : 每路传感器型号 (0=RP-C30-ST, 1=RF-C18.3-ST, 2=线性)、满格克数与补偿系数
 *          - g_fsr_mux_ron_ohm : 模拟开关 XL14051BDR 导通内阻补偿值 (Ω，默认 0，可在线微调)
 *          - g_fsr_tare_cmd    : 写 1 立即触发一键 10 路静态归零 (自动清回 0)
 */

#ifndef __APP_FSR_H
#define __APP_FSR_H

#include "app_cfg.h"
#include "bsp_fsr_adc.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 常量与传感器型号枚举
 * ============================================================================= */
#define APP_FSR_CH_COUNT              BSP_FSR_CH_COUNT /* 10 路压感通道 */
#define APP_FSR_NORM_MAX              1000u            /* 归一化满量程千分比 (1000 = 1.000) */
#define APP_FSR_EVENT_QUEUE_SIZE      64u              /* 规格书 5.3 节本地压感事件环形缓存长度 */
#define APP_FSR_DEFAULT_FORCE_MAX_G   2500u            /* 默认满格手按压力 2500g (2.5kg -> 1.000) */
#define APP_FSR_DEFAULT_CURVE_K_RPC30 150u             /* 大圆片 RP-C30-ST 默认补偿倍率 (0.200x, 抑制指尖局部塌陷偏高) */
#define APP_FSR_DEFAULT_CURVE_K_RFC18 1000u            /* 小褐片 RF-C18.3-ST 默认补偿倍率 (1.000x) */
#define APP_FSR_DEFAULT_DEADZONE      20u              /* 默认变化上报死区 (20 = 0.020) */
#define FSR_ADC_SAMPLES_PER_CH        4u               /* 每通道单轮采样均值次数 */
#define FSR_SWEEPS_PER_FRAME          2u               /* 2 轮 × 50ms = 100ms 输出一帧 */
#define FSR_TARE_SWEEPS               2u               /* 自动归零累计扫描轮数 (100ms) */
#define FSR_ADC_NOISE_FLOOR           8u               /* 去零偏后的微小底噪死区 (~6.4mV) */
#define FSR_FORCE_MAX_CLAMP_G         25000u           /* 物理克数输出饱和上限 (25kg) */

/**
 * @brief 压感传感器物理型号枚举
 */
typedef enum {
    APP_FSR_TYPE_RPC30 = 0u, /* RP-C30-ST   (Ø30mm 大圆片, 20g ~ 20kg, 规格书电导曲线) */
    APP_FSR_TYPE_RFC18 = 1u  /* RF-C18.3-ST (Ø18.3mm 褐色短尾, 20g ~ 6kg+, R=153.1*F^-0.69) */
} APP_FSR_SensorType_t;

/* =============================================================================
 * 2. 数据结构定义
 * ============================================================================= */

/**
 * @brief 单通道压感校准配置结构 (8 字节对齐，仅保留双型号克数反算所需参数)
 */
typedef struct {
    uint8_t sensor_type;  /* 传感器型号: 0=RP-C30-ST, 1=RF-C18.3-ST */
    uint8_t reserved;     /* 对齐保留字节 */
    uint16_t adc_min;     /* 静态零点 ADC (开机自动去皮，支持手动覆盖) */
    uint16_t force_max_g; /* 归一化 1.000 对应的目标满格压力克数 (默认 2500g) */
    uint16_t curve_k;     /* 灵敏度补偿倍率 (千分比, 默认 1000 = 1.000x) */
} APP_FSR_ChConfig_t;

/**
 * @brief 10 路压感实时快照结构 (供灯光引擎与蓝牙 0x23 快照接口原子读取)
 */
typedef struct {
    uint16_t adc_raw[APP_FSR_CH_COUNT];       /* 10 路滑动平均后原始 ADC (0 ~ 4095) */
    uint16_t force_g[APP_FSR_CH_COUNT];       /* 10 路净按压克数 (g) */
    uint16_t norm_permille[APP_FSR_CH_COUNT]; /* 10 路归一化压力 (0 ~ 1000) */
    uint32_t frame_cnt;                       /* 100ms 压感帧累计序号 */
} APP_FSR_Snapshot_t;

/**
 * @brief 压感变化事件记录结构 (携带球面经纬坐标，对应协议 0x21 / 0x22)
 */
typedef struct {
    uint32_t timestamp_ms;      /* 开机毫秒时间戳 */
    uint8_t zone_id;            /* 压感 / 光区编号 (0 ~ 9) */
    uint8_t theta_deg;          /* 球面极角 (0 ~ 180°, 0=球顶, 90=赤道, 180=球底) */
    uint16_t phi_deg;           /* 球面经度 (0 ~ 359°) */
    uint16_t pressure_permille; /* 归一化压感值 (0 ~ 1000) */
} APP_FSR_Event_t;

#if APP_CFG_ENABLE_DEBUG_WATCH
/**
 * @brief Keil Debug Watch 窗口实时观测结构体 (受 APP_CFG_ENABLE_DEBUG_WATCH 控制)
 */
typedef struct {
    uint16_t adc_raw[APP_FSR_CH_COUNT];       /* 10 路实时原始 ADC (0 ~ 4095) */
    uint16_t adc_zero[APP_FSR_CH_COUNT];      /* 10 路当前静态零点 ADC */
    uint16_t voltage_mv[APP_FSR_CH_COUNT];    /* 10 路实时引脚电压 (mV, 0 ~ 3300) */
    uint32_t res_ohm[APP_FSR_CH_COUNT];       /* 10 路反算传感器电阻 (Ω, 开路为 999999) */
    uint16_t force_g[APP_FSR_CH_COUNT];       /* 10 路换算真实净压力克数 (g) */
    uint16_t norm_permille[APP_FSR_CH_COUNT]; /* 10 路归一化千分比 (0 ~ 1000) */
    float norm_f[APP_FSR_CH_COUNT];           /* 10 路浮点归一化值 (0.000 ~ 1.000) */
    uint8_t max_ch;                           /* 当前最大压力通道号 (0 ~ 9) */
    uint8_t in1_pin_of_max;                   /* 最大压力通道对应的 IN1 物理针脚号 (2 ~ 11) */
    uint16_t max_force_g;                     /* 当前 10 路中最大压力克数 (g) */
    uint16_t max_norm_permille;               /* 当前 10 路中最大归一化值 (0 ~ 1000) */
    uint32_t scan_frame_cnt;                  /* 100ms 压感帧刷新计数 (确认任务存活) */
} APP_FSR_DebugView_t;
#endif

/* =============================================================================
 * 3. 全局配置与调试观测变量
 * ============================================================================= */
#if APP_CFG_ENABLE_DEBUG_WATCH
extern APP_FSR_DebugView_t g_fsr_debug; /* Keil Watch 实时观测看板 */
#endif
extern APP_FSR_ChConfig_t g_fsr_cfg[APP_FSR_CH_COUNT]; /* 10 路可在线微调配置表 */
extern volatile uint16_t g_fsr_mux_ron_ohm;            /* XL14051 模拟开关内阻补偿 (Ω) */
extern volatile uint8_t g_fsr_tare_cmd;                /* 写 1 触发一键静态归零 */

/* =============================================================================
 * 4. 导出函数接口
 * ============================================================================= */

/**
 * @brief  初始化 10 路压感配置、事件缓存并创建 5ms 非阻塞扫描任务
 * @param  无
 * @retval 无
 */
void APP_FSR_Init(void);

/**
 * @brief  触发一次 10 路静态零点自动归零 (非阻塞，在扫描任务中异步完成)
 * @param  无
 * @retval 无
 */
void APP_FSR_RequestTare(void);

/**
 * @brief  线程安全地获取最新一帧 10 路压感快照 (原始 ADC / 克数 / 归一化值)
 * @param  out: 输出快照结构体指针
 * @retval 无
 */
void APP_FSR_GetSnapshot(APP_FSR_Snapshot_t *out);

/**
 * @brief  设置压感变化事件的死区判定阈值 (千分比，默认 20 = 0.020)
 * @param  deadzone_permille: 死区阈值 (1 ~ 500)
 * @retval 无
 */
void APP_FSR_SetReportDeadzone(uint16_t deadzone_permille);

/**
 * @brief  开关压感变化事件采集 (对应协议 0x20: false=关闭上报与缓存, true=推送+缓存同时开启)
 * @param  enable: true-开启采集写入缓存; false-暂停写入缓存
 * @retval 无
 */
void APP_FSR_SetEventEnable(bool enable);

/**
 * @brief  从本地 64 条环形缓存中批量读取压感变化事件 (供 0x22 拉取接口使用)
 * @param  out_buf   : 输出事件数组指针
 * @param  max_cnt   : 本次最多读取条数 (如蓝牙单帧最多 11 条)
 * @param  clear_read: true-读取后从队列弹出; false-仅预览不清除
 * @retval 实际读取到的事件条数
 */
uint8_t APP_FSR_EventReadBatch(APP_FSR_Event_t *out_buf, uint8_t max_cnt, bool clear_read);

/**
 * @brief  独立游标读取尚未主动推送的新压感事件 (供 0x21 推送使用，不影响 0x22 本地缓存)
 * @param  out_buf: 输出事件数组指针
 * @param  max_cnt: 本次最多读取条数 (如 11 条)
 * @retval 实际读取到的待推送事件条数
 */
uint8_t APP_FSR_EventReadForPush(APP_FSR_Event_t *out_buf, uint8_t max_cnt);

/**
 * @brief  获取本地压感事件缓存当前未读条数
 * @param  无
 * @retval 未读条数 (0 ~ 64)
 */
uint8_t APP_FSR_GetEventCount(void);

/**
 * @brief  获取自上次清空以来因缓存满丢弃的事件条数 (饱和上限 255)
 * @param  无
 * @retval 丢弃计数 (0 ~ 255)
 */
uint8_t APP_FSR_GetDropCount(void);

/**
 * @brief  清空本地压感事件缓存并复位丢弃计数
 * @param  无
 * @retval 无
 */
void APP_FSR_ClearEvents(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_FSR_H */
