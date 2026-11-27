/**
 * @file    mid_sensor_util.h
 * @brief   通用 ADC 单次快照电流滤波与 EXTI/FG 脉冲工况监测组件头文件
 * @details 沉淀自 2026-534 强 PWM 纹波与无刷电机实战的两个零硬件耦合算法组件：
 *          1. MID_AdcFilter_t:
 *             - DMA 缓冲去极值均值 + 16 点单次快照滑动平均，保证同一份快照换算出的 raw/mV/mA 严格自洽；
 *             - 内置起步浪涌屏蔽与连续过流确认，中途任意 1ms 恢复立即清零不跨次累积。
 *          2. MID_PulseMonitor_t:
 *             - EXTI 极简上升/下降沿计数 (<0.5us) + 100ms 窗口估算频率 (Hz) + 毛刺滤除在转判定；
 *             - 内置与电机运行状态联动的 run_no_pulse_ms 计时器，仅在过起步屏蔽期后累加，
 *               停机或换向死区自动归零，彻底杜绝换向瞬间误报堵转。
 */

#ifndef __MID_SENSOR_UTIL_H
#define __MID_SENSOR_UTIL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef MID_ADC_FILTER_WIN_SIZE
#define MID_ADC_FILTER_WIN_SIZE     16u     /**< ADC 滑动平均环形窗口深度 (建议 2 的幂) */
#endif

/* =============================================================================
 * 1. ADC 单次快照滑动平均与启动浪涌屏蔽过流监测器
 * ============================================================================= */

typedef struct {
    uint16_t          ring[MID_ADC_FILTER_WIN_SIZE]; /**< 滑动平均环形缓冲 */
    uint32_t          ring_sum;                      /**< 窗口累加和 */
    uint8_t           ring_idx;                      /**< 当前写入游标 */
    bool              primed;                        /**< 是否已完成首样本预填 */

    uint16_t          vref_mv;                       /**< ADC 参考电压 (mV, 如 3300) */
    uint16_t          full_scale;                    /**< ADC 满量程码值 (如 4095) */
    uint16_t          sens_mv_per_a;                 /**< 电流采样灵敏度 (mV/A, 如 600 表示 0.6V/A) */

    volatile uint16_t filt_raw;                      /**< 单次快照滤波后 ADC 码值 */
    volatile uint16_t filt_mv;                       /**< 同一快照换算电压 (mV) */
    volatile uint16_t filt_ma;                       /**< 同一快照换算电流 (mA) */

    uint16_t          over_ms;                       /**< 连续过流计时 (ms, 回落即清零) */
    volatile bool     over_latched;                  /**< 过流确认锁存标志 */
} MID_AdcFilter_t;

/**
 * @brief  计算 ADC DMA 缓冲去极值均值 (去掉 1 个最大值和 1 个最小值后求平均)
 * @param  dma_buf: ADC DMA 采样数组
 * @param  len    : 样本数 (len > 2 时去极值，否则直接平均)
 * @retval 均值原始码值
 */
uint16_t MID_AdcFilter_TrimmedMean(const uint16_t *dma_buf, uint16_t len);

/**
 * @brief  初始化 ADC 电流滤波与过流监测实例
 * @param  f            : 实例指针
 * @param  vref_mv      : 参考电压 (mV, 默认 3300)
 * @param  full_scale   : 满量程码值 (12 位 ADC 为 4095)
 * @param  sens_mv_per_a: 电流换算灵敏度 (mV/A, 传 0 表示仅换算 mV 不算 mA)
 */
void MID_AdcFilter_Init(MID_AdcFilter_t *f, uint16_t vref_mv,
                        uint16_t full_scale, uint16_t sens_mv_per_a);

/**
 * @brief  喂入 1 个最新 ADC 样本并同步刷新一致的 raw / mV / mA 快照 (建议每 1ms 调用)
 */
void MID_AdcFilter_Update(MID_AdcFilter_t *f, uint16_t raw_sample);

/**
 * @brief  每 1ms 执行启动浪涌屏蔽 + 连续过流堵转监测 (回落即清零，不跨次累积)
 * @param  f         : 实例指针
 * @param  is_running: 电机当前是否处于有效运转中 (停机或换向死区传 false 自动复位)
 * @param  run_ms    : 电机本次连续有效运行时长 (ms)
 * @param  blank_ms  : 起步浪涌电流屏蔽时间 (ms, 如 250)
 * @param  thresh_ma : 过流阈值 (mA, 传 0 禁用)
 * @param  confirm_ms: 连续过流确认时间 (ms, 如 500 ~ 2000)
 * @retval true-已触发过流堵转锁存, false-正常
 */
bool MID_AdcFilter_CheckOverCurrent_1ms(MID_AdcFilter_t *f, bool is_running, uint32_t run_ms,
                                        uint32_t blank_ms, uint16_t thresh_ma, uint16_t confirm_ms);

/**
 * @brief  清零过流计时与锁存标志 (在堵转退料重试或消警时调用)
 */
void MID_AdcFilter_ClearLatch(MID_AdcFilter_t *f);

/* =============================================================================
 * 2. EXTI / FG 脉冲测频与起步屏蔽无脉冲堵转监测器
 * ============================================================================= */

typedef struct {
    volatile uint32_t isr_pulse_cnt;    /**< EXTI 中断内累加的原始脉冲计数 */
    uint32_t          last_raw_cnt;     /**< 上一毫秒快照 */
    uint32_t          win_pulses;       /**< 当前测频窗口内累计脉冲数 */
    uint16_t          win_elapsed_ms;   /**< 当前测频窗口已流逝毫秒数 */

    uint16_t          freq_win_ms;      /**< 测频统计窗口 (ms, 默认 100 -> 10Hz 分辨率) */
    uint8_t           min_spin_pulses;  /**< 窗口内判定在转的最少脉冲数 (默认 2, 防单毛刺) */
    uint16_t          stop_timeout_ms;  /**< 无脉冲停转判定时长 (ms, 默认 200) */

    volatile uint16_t freq_hz;          /**< 实时估算频率 (Hz) */
    volatile uint16_t idle_ms;          /**< 距上次脉冲的总空闲时长 (ms) */
    volatile uint16_t run_no_pulse_ms;  /**< 运转且过起步屏蔽期后的连续无脉冲时长 (ms) */
    volatile bool     spinning;         /**< 稳定在转标志 */
} MID_PulseMonitor_t;

/**
 * @brief  初始化 EXTI/FG 脉冲工况监测器
 * @param  m              : 实例指针
 * @param  freq_win_ms    : 测频窗口时长 (ms, 传 0 默认 100ms)
 * @param  min_spin_pulses: 判定在转最少脉冲数 (传 0 默认 2)
 * @param  stop_timeout_ms: 无脉冲自动判停时长 (ms, 传 0 默认 200ms)
 */
void MID_PulseMon_Init(MID_PulseMonitor_t *m, uint16_t freq_win_ms,
                       uint8_t min_spin_pulses, uint16_t stop_timeout_ms);

/**
 * @brief  EXTI 硬件中断内极简计数入口 (<0.5us, 零 FreeRTOS 调用)
 */
static inline void MID_PulseMon_OnEdgeISR(MID_PulseMonitor_t *m)
{
    if (m != NULL) {
        m->isr_pulse_cnt++;
    }
}

/**
 * @brief  每 1ms 更新脉冲活跃度、估算频率与过起步屏蔽无脉冲时长
 * @param  m         : 实例指针
 * @param  is_running: 对应电机当前是否处于有效驱动运转中
 * @param  run_ms    : 对应电机本次连续有效运行时长 (ms)
 * @param  blank_ms  : 起步屏蔽时长 (ms, 如 250)
 */
void MID_PulseMon_Update_1ms(MID_PulseMonitor_t *m, bool is_running,
                             uint32_t run_ms, uint32_t blank_ms);

/**
 * @brief  判断对应电机是否已触发“运转无 FG 脉冲堵转”
 * @param  m         : 实例指针
 * @param  timeout_ms: 允许无脉冲超时时长 (ms, 如 1500; 传 0 恒返回 false)
 * @retval true-确认无脉冲堵转, false-正常
 */
bool MID_PulseMon_IsStalled(const MID_PulseMonitor_t *m, uint16_t timeout_ms);

/**
 * @brief  清零无脉冲堵转计时 (换向或重试时调用)
 */
void MID_PulseMon_ClearStall(MID_PulseMonitor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* __MID_SENSOR_UTIL_H */
