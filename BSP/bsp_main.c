/**
 * @file    bsp_main.c
 * @brief   2026-544 板级硬件驱动统一初始化入口
 */

#include "bsp_main.h"
#include "bsp_GPIO.h"
#include "bsp_ws2812.h"
#include "bsp_fsr_adc.h"

/**
 * @brief  初始化全部底层板级外设驱动 (GPIO 安全初态 -> WS2812B 乒乓 DMA -> 压感 ADC/MUX)
 * @param  无
 * @retval 无
 */
void BSP_Init(void)
{
    /* 1. 板级 GPIO 安全初态与 JTAG 释放 */
    BSP_GPIO_Init();

    /* 2. 幻彩灯带 TIM2_CH1 + DMA1_Channel2 乒乓驱动初始化 (初始保持断电高阻) */
    BSP_WS2812_Init();

    /* 3. 10 路压感多路复用与 ADC1_IN4 (PA4, 12MHz + 自校准) 初始化 */
    BSP_FSR_ADC_Init();
}
