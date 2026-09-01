#ifndef __BSP_GPIO_H
#define __BSP_GPIO_H

#include "bsp_main.h"

/* 常用板载外设 GPIO 抽象定义示例 (可根据具体硬件引脚进行扩展) */
#define BSP_GPIO_Write(PORT, PIN, STATE) HAL_GPIO_WritePin(PORT, PIN, (STATE) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define BSP_GPIO_Read(PORT, PIN)         (HAL_GPIO_ReadPin(PORT, PIN) == GPIO_PIN_SET)
#define BSP_GPIO_Toggle(PORT, PIN)       HAL_GPIO_TogglePin(PORT, PIN)

void BSP_GPIO_Init(void);

#endif /* __BSP_GPIO_H */
