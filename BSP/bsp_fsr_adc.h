/**
 * @file    bsp_fsr_adc.h
 * @brief   2026-544 10 路薄膜压感多路复用 (双 XL14051BDR) 与 ADC1_IN4 (PA4) 驱动接口
 * @details 硬件拓扑：
 *          - 10 路压感共接 +3.3V (IN1 Pin 1)，分线接入 31_1 (8 路) 与 31_2 (2 路)；
 *          - 两片开关 COM 公共端短接，经 10K 1% 下拉电阻 (42_1) + 100nF 电容 (43_1)
 *            送入 GS358 电压跟随器输出至 MCU PA4 (ADC1_IN4)；
 *          - 切换通道严格执行“先断后通 (Break-Before-Make)”，防止两片开关同时导通短路。
 */

#ifndef __BSP_FSR_ADC_H
#define __BSP_FSR_ADC_H

#include "bsp_main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 压感物理通道常量定义
 * ============================================================================= */
#define BSP_FSR_CH_COUNT            10u   /* 硬件总压感通道数 (0 ~ 9) */
#define BSP_FSR_ADC_MAX_RAW         4095u /* 12 位 ADC 满量程码值 */
#define BSP_FSR_VREF_MV             3300u /* 参考电压 VDDA (mV) */
#define BSP_FSR_PULLDOWN_OHM        10000u /* 板载分压下拉电阻 42_1 阻值 (10K 1%) */

/* =============================================================================
 * 2. 导出驱动接口
 * ============================================================================= */

/**
 * @brief  初始化 ADC1_IN4 (PA4, 12MHz 时钟 + 硬件自校准) 并确保 10 路多路开关初始全断开
 * @param  无
 * @retval 无
 */
void BSP_FSR_ADC_Init(void);

/**
 * @brief  断开两片 XL14051BDR 的全部通道 (PB4=1 且 PA11=1)
 * @param  无
 * @retval 无
 */
void BSP_FSR_MuxDisableAll(void);

/**
 * @brief  按硬件真值表以先断后通顺序选通指定压感通道 (0 ~ 9，严格按顺序对应 IN1 Pin 2 ~ Pin 11)
 * @param  ch: 逻辑压感通道号 (0 ~ 9 依次对应 IN1 物理针脚 Pin 2 ~ Pin 11)
 * @retval true-选通成功; false-通道号越界 (已安全全断开)
 */
bool BSP_FSR_MuxSelect(uint8_t ch);

/**
 * @brief  对当前已稳定选通的通道执行 ADC1_IN4 多次采样均值滤波 (自动丢弃首采)
 * @param  sample_cnt: 有效累加采样次数 (1 ~ 16，推荐 4 次)
 * @retval 12 位 ADC 均值 (0 ~ 4095)
 */
uint16_t BSP_FSR_ADC_ReadAvg(uint8_t sample_cnt);

/**
 * @brief  查询指定逻辑通道对应的物理接插件 IN1 (ZH1.5-11P) 引脚号 (便于丝印核对)
 * @param  ch: 逻辑压感通道号 (0 ~ 9)
 * @retval IN1 物理针脚号 (2 ~ 11); 越界返回 0
 */
uint8_t BSP_FSR_GetIn1Pin(uint8_t ch);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_FSR_ADC_H */
