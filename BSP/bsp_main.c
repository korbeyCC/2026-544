#include "bsp_main.h"
#include "bsp_GPIO.h"

void BSP_Init(void)
{
    /* 底层板级通用硬件外设驱动初始化 */
    BSP_GPIO_Init();
}
