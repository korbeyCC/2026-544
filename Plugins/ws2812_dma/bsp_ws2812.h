/**
 * @file    bsp_ws2812.h
 * @brief   2026-544 幻彩灯带 (XGM-HC0807-0512-001 / WS2812B 兼容) 乒乓 DMA 驱动接口
 * @details 硬件设计要点：
 *          1. 数据输出：PA0 (TIM2_CH1) 800kHz PWM 经 RS4G125XP (PB5=1OE# 低有效) 缓冲输出；
 *          2. 零冲突 DMA：采用 TIM2_UP (DMA1_Channel2) 向 TIM2->CCR1 搬运脉冲宽度，
 *             彻底规避 TIM2_CH1 与 USART1_RX 共用 DMA1_Channel5 的冲突；
 *          3. 极省 RAM：仅使用 8 颗灯珠的乒乓循环缓冲 (384B)，中断优先级设为 1 (高于 FreeRTOS
 *             临界区阈值 5)，ISR 内零 RTOS API 调用，保障 800kHz 时序零抖动；
 *          4. 严格匹配 XGM0807 规格书：GRB 高位先发，T0H=0.319us、T1H=0.667us、Reset>120us。
 */

#ifndef __BSP_WS2812_H
#define __BSP_WS2812_H

#include "bsp_main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 灯带物理规格常量定义
 * ============================================================================= */
#define BSP_WS2812_LED_COUNT 150u /* 物理串联灯珠总数 (15 列 × 10 行) */

/* =============================================================================
 * 2. 导出驱动接口
 * ============================================================================= */

/**
 * @brief  初始化 WS2812B 灯带 TIM2_CH1 (PA0) 与 DMA1_Channel2 (TIM2_UP) 乒乓驱动
 * @note   初始化后灯带保持断电且数据口高阻态，需调用 BSP_WS2812_PowerOn() 开启供电
 * @param  无
 * @retval 无
 */
void BSP_WS2812_Init(void);

/**
 * @brief  按防倒灌时序开启灯带供电 (先 PA8=0 开电源 -> 延时 5ms -> 再 PB5=0 使能数据缓冲)
 * @param  无
 * @retval 无
 */
void BSP_WS2812_PowerOn(void);

/**
 * @brief  按防倒灌时序关断灯带供电 (先等帧空闲 -> PB5=1 禁缓冲高阻 -> 再 PA8=1 关 PMOS)
 * @param  无
 * @retval 无
 */
void BSP_WS2812_PowerOff(void);

/**
 * @brief  查询当前灯带电源是否处于开启态
 * @param  无
 * @retval true-灯带电源已开启; false-灯带电源已关断
 */
bool BSP_WS2812_IsPowerOn(void);

/**
 * @brief  清空绘制显存为全黑 (0, 0, 0)，需调用 BSP_WS2812_Refresh() 生效
 * @param  无
 * @retval 无
 */
void BSP_WS2812_ClearAll(void);

/**
 * @brief  将全部绘制显存统一填充为指定 RGB 颜色，需调用 BSP_WS2812_Refresh() 生效
 * @param  r: 红色通道值 (0 ~ 255)
 * @param  g: 绿色通道值 (0 ~ 255)
 * @param  b: 蓝色通道值 (0 ~ 255)
 * @retval 无
 */
void BSP_WS2812_FillAll(uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief  设置指定物理序号灯珠的 RGB 颜色 (内部自动按 GRB 顺序存放)
 * @param  phys_idx: 物理灯珠索引 (0 ~ BSP_WS2812_LED_COUNT - 1)
 * @param  r       : 红色通道值 (0 ~ 255)
 * @param  g       : 绿色通道值 (0 ~ 255)
 * @param  b       : 蓝色通道值 (0 ~ 255)
 * @retval 无
 */
void BSP_WS2812_SetPixel(uint16_t phys_idx, uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief  将全部绘制显存快照提交并启动一次异步乒乓 DMA 刷新
 * @param  无
 * @retval true-成功启动本帧 DMA 刷新; false-上一帧仍在发送、电源未开或 Flash 正在锁定
 */
bool BSP_WS2812_Refresh(void);

/**
 * @brief  查询当前 DMA 帧是否正在发送中
 * @param  无
 * @retval true-正在发送; false-已空闲
 */
bool BSP_WS2812_IsBusy(void);

/**
 * @brief  锁定灯带刷新并等待当前正在发送的 DMA 帧完成 (供 Flash 擦写前调用防花屏)
 * @param  timeout_ms: 最大等待超时时间 (毫秒，通常 15ms 即可覆盖整帧 ~4.8ms)
 * @retval true-已安全进入空闲并加锁; false-等待超时 (仍已加锁防止新帧启动)
 */
bool BSP_WS2812_LockAndWaitIdle(uint32_t timeout_ms);

/**
 * @brief  解除灯带刷新锁定 (供 Flash 擦写完成后调用)
 * @param  无
 * @retval 无
 */
void BSP_WS2812_Unlock(void);

/**
 * @brief  DMA1_Channel2 乒乓传输中断处理函数 (由 stm32f1xx_it.c 的 DMA1_Channel2_IRQHandler 调用)
 * @note   抢占优先级为 1 (高于 FreeRTOS 临界区)，严禁在内部调用任何 FreeRTOS API
 * @param  无
 * @retval 无
 */
void BSP_WS2812_DmaIrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_WS2812_H */
