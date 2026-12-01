/**
 * @file    bsp_GPIO.h
 * @brief   2026-544 V1.1 硬件板载 GPIO 引脚映射与安全初态初始化接口
 */

#ifndef __BSP_GPIO_H
#define __BSP_GPIO_H

#include "bsp_main.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 通用 GPIO 读写封装宏
 * ============================================================================= */
#define BSP_GPIO_Write(PORT, PIN, STATE) HAL_GPIO_WritePin((PORT), (PIN), (STATE) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define BSP_GPIO_Read(PORT, PIN)         (HAL_GPIO_ReadPin((PORT), (PIN)) == GPIO_PIN_SET)
#define BSP_GPIO_Toggle(PORT, PIN)       HAL_GPIO_TogglePin((PORT), (PIN))

/* =============================================================================
 * 2. 2026-544 V1.1 硬件引脚映射表 (依据硬件资源与引脚手册)
 * ============================================================================= */

/* 灯带电源高边开关 (MOSCF_1: 低电平导通光耦开启 PMOS 供电，高电平关断) */
#define BSP_LED_PWR_PORT        GPIOA
#define BSP_LED_PWR_PIN         GPIO_PIN_8

/* 灯带数据三态缓冲器使能 (HC_1_OE_1 -> RS4G125XP 1OE#: 低电平使能，高电平高阻防倒灌) */
#define BSP_LED_OE_PORT         GPIOB
#define BSP_LED_OE_PIN          GPIO_PIN_5

/* 10 路压感多路复用控制 (双 XL14051BDR，PB4 与 PA11 互斥低电平使能，严禁同低) */
#define BSP_MUX_INH1_PORT       GPIOB
#define BSP_MUX_INH1_PIN        GPIO_PIN_4   /* CD4051BINH_1 (默认 JTAG NJTRST，需禁 JTAG) */
#define BSP_MUX_INH2_PORT       GPIOA
#define BSP_MUX_INH2_PIN        GPIO_PIN_11  /* CD4051BINH_2 */
#define BSP_MUX_A_PORT          GPIOB
#define BSP_MUX_A_PIN           GPIO_PIN_3   /* CD4051BA (LSB, 默认 JTAG JTDO，需禁 JTAG) */
#define BSP_MUX_B_PORT          GPIOA
#define BSP_MUX_B_PIN           GPIO_PIN_15  /* CD4051BB (默认 JTAG JTDI，需禁 JTAG) */
#define BSP_MUX_C_PORT          GPIOA
#define BSP_MUX_C_PIN           GPIO_PIN_12  /* CD4051BC (MSB) */

/* 蓝牙模块 HF-BL500 控制与状态脚 */
#define BSP_BLE_EN_PORT         GPIOB
#define BSP_BLE_EN_PIN          GPIO_PIN_1   /* LY_EN_1 / WAKEUP: 低电平唤醒并使能 UART 接收 */
#define BSP_BLE_FR_PORT         GPIOA
#define BSP_BLE_FR_PIN          GPIO_PIN_7   /* LY_FR_1 / MANUFACTURE: 低电平 >5s 恢复出厂，平时保持高 */
#define BSP_BLE_BCTS_PORT       GPIOA
#define BSP_BLE_BCTS_PIN        GPIO_PIN_5   /* LY_BCTS_1: 输入，高电平表示模块有数据待发 */

/* 快充芯片 SW6106 预留交互脚 */
#define BSP_SW_KEY_PORT         GPIOB
#define BSP_SW_KEY_PIN          GPIO_PIN_12  /* SW_KEY_1: 高电平导通 NPN 拉低 KEY */
#define BSP_SW_SCK_PORT         GPIOB
#define BSP_SW_SCK_PIN          GPIO_PIN_13  /* SW_LED1/SCK_1: 预留软件 I2C SCL */
#define BSP_SW_SDA_PORT         GPIOB
#define BSP_SW_SDA_PIN          GPIO_PIN_14  /* SW_LED2/SDA_1: 预留软件 I2C SDA */
#define BSP_SW_IRQ_PORT         GPIOB
#define BSP_SW_IRQ_PIN          GPIO_PIN_15  /* SW_LED3/IRQ_1: 预留中断输入 */

/* =============================================================================
 * 3. 导出函数接口
 * ============================================================================= */

/**
 * @brief  初始化 2026-544 全部板级控制与状态 GPIO（含禁 JTAG 释放 PB3/PB4/PA15 与安全初始电平）
 * @param  无
 * @retval 无
 */
void BSP_GPIO_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_GPIO_H */
