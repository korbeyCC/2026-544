/**
 * @file    mid_sensor_util.c
 * @brief   通用 ADC 单次快照电流滤波与 EXTI/FG 脉冲工况监测组件实现
 */

#include "mid_sensor_util.h"
#include <string.h>

/* =============================================================================
 * 1. ADC 单次快照滑动平均与启动浪涌屏蔽过流监测实现
 * ============================================================================= */

uint16_t MID_AdcFilter_TrimmedMean(const uint16_t *dma_buf, uint16_t len)
{
    if (dma_buf == NULL || len == 0u) {
        return 0u;
    }

    uint32_t sum     = 0u;
    uint16_t min_val = 0xFFFFu;
    uint16_t max_val = 0u;

    for (uint16_t i = 0u; i < len; i++) {
        uint16_t v = dma_buf[i];
        sum += v;
        if (v < min_val) min_val = v;
        if (v > max_val) max_val = v;
    }

    if (len > 2u) {
        return (uint16_t)((sum - min_val - max_val) / (uint32_t)(len - 2u));
    }
    return (uint16_t)(sum / len);
}

void MID_AdcFilter_Init(MID_AdcFilter_t *f, uint16_t vref_mv,
                        uint16_t full_scale, uint16_t sens_mv_per_a)
{
    if (f == NULL) {
        return;
    }
    memset(f, 0, sizeof(MID_AdcFilter_t));
    f->vref_mv       = (vref_mv > 0u) ? vref_mv : 3300u;
    f->full_scale    = (full_scale > 0u) ? full_scale : 4095u;
    f->sens_mv_per_a = sens_mv_per_a;
}

void MID_AdcFilter_Update(MID_AdcFilter_t *f, uint16_t raw_sample)
{
    if (f == NULL) {
        return;
    }

    /* 首样本预填充整个窗口，避免上电前 16ms 从 0 缓慢爬升造成测量失真 */
    if (!f->primed) {
        f->primed   = true;
        f->ring_sum = 0u;
        f->ring_idx = 0u;
        for (uint8_t i = 0u; i < MID_ADC_FILTER_WIN_SIZE; i++) {
            f->ring[i]   = raw_sample;
            f->ring_sum += raw_sample;
        }
    } else {
        f->ring_sum -= f->ring[f->ring_idx];
        f->ring[f->ring_idx] = raw_sample;
        f->ring_sum += raw_sample;

        f->ring_idx++;
        if (f->ring_idx >= MID_ADC_FILTER_WIN_SIZE) {
            f->ring_idx = 0u;
        }
    }

    /* 基于同一份滤波后 raw 快照同步换算 mV 与 mA，杜绝 20kHz PWM 纹波下的多读不一致 */
    uint32_t raw = f->ring_sum / MID_ADC_FILTER_WIN_SIZE;
    uint32_t mv  = (raw * f->vref_mv + (f->full_scale / 2u)) / f->full_scale;
    uint32_t ma  = (f->sens_mv_per_a > 0u)
                       ? ((mv * 1000u + (f->sens_mv_per_a / 2u)) / f->sens_mv_per_a)
                       : 0u;

    f->filt_raw = (uint16_t)raw;
    f->filt_mv  = (uint16_t)mv;
    f->filt_ma  = (uint16_t)ma;
}

bool MID_AdcFilter_CheckOverCurrent_1ms(MID_AdcFilter_t *f, bool is_running, uint32_t run_ms,
                                        uint32_t blank_ms, uint16_t thresh_ma, uint16_t confirm_ms)
{
    if (f == NULL) {
        return false;
    }

    if (is_running) {
        if (run_ms >= blank_ms && thresh_ma > 0u && confirm_ms > 0u) {
            if (f->filt_ma >= thresh_ma) {
                if (f->over_ms < 60000u) {
                    f->over_ms++;
                }
                if (f->over_ms >= confirm_ms) {
                    f->over_latched = true;
                }
            } else {
                /* 任意 1ms 回落至阈值以下立即清零，严禁跨次累积 */
                f->over_ms = 0u;
            }
        } else {
            f->over_ms = 0u;
        }
    } else {
        /* 停机或换向死区期间自动清零 */
        f->over_ms      = 0u;
        f->over_latched = false;
    }

    return f->over_latched;
}

void MID_AdcFilter_ClearLatch(MID_AdcFilter_t *f)
{
    if (f != NULL) {
        f->over_ms      = 0u;
        f->over_latched = false;
    }
}

/* =============================================================================
 * 2. EXTI / FG 脉冲测频与起步屏蔽无脉冲堵转监测实现
 * ============================================================================= */

void MID_PulseMon_Init(MID_PulseMonitor_t *m, uint16_t freq_win_ms,
                       uint8_t min_spin_pulses, uint16_t stop_timeout_ms)
{
    if (m == NULL) {
        return;
    }
    memset(m, 0, sizeof(MID_PulseMonitor_t));
    m->freq_win_ms     = (freq_win_ms > 0u) ? freq_win_ms : 100u;
    m->min_spin_pulses = (min_spin_pulses > 0u) ? min_spin_pulses : 2u;
    m->stop_timeout_ms = (stop_timeout_ms > 0u) ? stop_timeout_ms : 200u;
    m->idle_ms         = m->stop_timeout_ms;
}

void MID_PulseMon_Update_1ms(MID_PulseMonitor_t *m, bool is_running,
                             uint32_t run_ms, uint32_t blank_ms)
{
    if (m == NULL) {
        return;
    }

    uint32_t now_cnt = m->isr_pulse_cnt;
    uint32_t delta   = now_cnt - m->last_raw_cnt; /* 无符号减法天然防 32 位回绕 */
    m->last_raw_cnt  = now_cnt;

    if (delta > 0u) {
        m->win_pulses     += delta;
        m->idle_ms         = 0u;
        m->run_no_pulse_ms = 0u;
        if (m->win_pulses >= m->min_spin_pulses) {
            m->spinning = true;
        }
    } else {
        if (m->idle_ms < 60000u) {
            m->idle_ms++;
        }
        if (m->idle_ms >= m->stop_timeout_ms) {
            m->spinning = false;
            m->freq_hz  = 0u;
        }
        if (is_running && run_ms >= blank_ms) {
            if (m->run_no_pulse_ms < 60000u) {
                m->run_no_pulse_ms++;
            }
        } else {
            /* 停机、起步屏蔽期或换向死区自动归零，杜绝换向瞬间误判堵转 */
            m->run_no_pulse_ms = 0u;
        }
    }

    m->win_elapsed_ms++;
    if (m->win_elapsed_ms >= m->freq_win_ms) {
        m->win_elapsed_ms = 0u;
        uint32_t hz       = (m->win_pulses * 1000u) / m->freq_win_ms;
        m->freq_hz        = (hz > 65535u) ? 65535u : (uint16_t)hz;
        m->spinning       = (m->win_pulses >= m->min_spin_pulses) &&
                            (m->idle_ms < m->stop_timeout_ms);
        m->win_pulses     = 0u;
    }
}

bool MID_PulseMon_IsStalled(const MID_PulseMonitor_t *m, uint16_t timeout_ms)
{
    if (m == NULL || timeout_ms == 0u) {
        return false;
    }
    return (m->run_no_pulse_ms >= timeout_ms);
}

void MID_PulseMon_ClearStall(MID_PulseMonitor_t *m)
{
    if (m != NULL) {
        m->run_no_pulse_ms = 0u;
    }
}
