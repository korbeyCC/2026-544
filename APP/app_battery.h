/**
 * @file    app_battery.h
 * @brief   2026-544 电池电量与充放电状态后台监控任务接口 (基于 SW6106)
 * @details 当 app_cfg.h 中 APP_CFG_ENABLE_DEBUG_WATCH == 1 时，暴露以下 Keil Watch 变量：
 *          - g_batt_debug        : 在线状态、电量 %、充电/快充状态、VBAT/VOUT/ICharge/NTC(mV) 及原始寄存器
 *          - g_batt_key_pulse_cmd: 写 1 立即通过 PB12 输出 100ms 短按脉冲唤醒 SW6106 (自动清 0)
 */

#ifndef __APP_BATTERY_H
#define __APP_BATTERY_H

#include "app_cfg.h"
#include "bsp_sw6106.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 电池监控参数配置
 * ============================================================================= */
#define APP_BATT_OFFLINE_ERR_TH 3u   /* 连续 NACK 达到 3 次判定为离线 (抗偶发干扰抖动) */
#define APP_BATT_KEY_PULSE_MS   100u /* 模拟短按 SW_KEY 唤醒脉宽 (ms) */

#if APP_CFG_ENABLE_DEBUG_WATCH
/* =============================================================================
 * 1. Keil Debug 实时观测看板结构体 (受 APP_CFG_ENABLE_DEBUG_WATCH 控制)
 * ============================================================================= */
typedef struct {
    BSP_SW6106_Info_t    info;          /* 电源芯片纯业务状态快照 (SW6106 / SW6201S 统一格式) */
    BSP_SW6106_RawRegs_t raw_regs;      /* 型号、版本与原始寄存器统一观测区 */
    uint8_t              pd_en;         /* 统一展开: 1=PD/C口输入快充已使能 (SW6106:0x24[3]=1 / SW6201S:0x1B[3]=0) */
    uint8_t              pd_sink_en;    /* 统一展开: 1=PD Sink 已使能 (SW6106:0x5F[1]=1 / SW6201S:0x1C[4]=0) */
    uint32_t             poll_ok_cnt;   /* 累计通信成功次数 */
    uint32_t             poll_err_cnt;  /* 累计通信失败 (NACK) 次数 */
    uint8_t              irq_pin_level; /* PB15 (SW_LED3/IRQ) 当前物理电平 */
} APP_Battery_DebugView_t;

extern APP_Battery_DebugView_t g_batt_debug;         /* Keil Watch 电池调试看板 */
extern volatile uint8_t        g_batt_key_pulse_cmd; /* 写 1 触发 PB12 100ms 按键脉冲 */
#endif

/* =============================================================================
 * 2. 导出应用接口
 * ============================================================================= */

/**
 * @brief  初始化电池监控模块并创建低优先级 SW6106 轮询任务 (500ms 周期)
 * @param  无
 * @retval 无
 */
void APP_Battery_Init(void);

/**
 * @brief  线程安全地获取最新电池与充电状态快照 (供蓝牙 0x02 与业务层无阻塞读取)
 * @param  out: 输出状态结构体指针
 * @retval 无
 */
void APP_Battery_GetInfo(BSP_SW6106_Info_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __APP_BATTERY_H */
