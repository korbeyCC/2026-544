#include "app_main.h"
#include "bsp_main.h"
#include "app_Data.h"
#include "app_Show.h"
#include "app_Menu.h"
#include "mid_Key.h"
#include "mid_signal.h"
#include "mid_TM1650.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <stdio.h>
#include <stdarg.h>

#if APP_CFG_ENABLE_DEBUG_PRINT
static SemaphoreHandle_t xDebugMutex = NULL;

/**
 * @brief  调试串口格式化输出 (线程安全 + 调度器状态感知)
 */
void Debug_Printf(const char *format, ...)
{
    if (xDebugMutex == NULL && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xDebugMutex = xSemaphoreCreateMutex();
    }

    char buffer[256];
    va_list args;
    va_start(args, format);
    int len = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (len > 0) {
        if (xDebugMutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
            if (xSemaphoreTake(xDebugMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                HAL_UART_Transmit(&APP_CFG_DEBUG_UART_HANDLE, (uint8_t *)buffer, (uint16_t)len, 50);
                xSemaphoreGive(xDebugMutex);
            }
        } else {
            HAL_UART_Transmit(&APP_CFG_DEBUG_UART_HANDLE, (uint8_t *)buffer, (uint16_t)len, 50);
        }
    }
}

/**
 * @brief  调试串口二进制高速数据块下发
 */
void Debug_SendData(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0) return;

    if (xDebugMutex == NULL && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xDebugMutex = xSemaphoreCreateMutex();
    }

    if (xDebugMutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        if (xSemaphoreTake(xDebugMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            HAL_UART_Transmit(&APP_CFG_DEBUG_UART_HANDLE, (uint8_t *)data, len, 20);
            xSemaphoreGive(xDebugMutex);
        }
    } else {
        HAL_UART_Transmit(&APP_CFG_DEBUG_UART_HANDLE, (uint8_t *)data, len, 20);
    }
}
#endif

/**
 * @brief  应用层总初始化与任务创生分发入口
 * @note   严格根据 app_cfg.h 中的宏条件按需创生 FreeRTOS 任务
 */
void APP_Init(void)
{
    /* 1. 板级硬件基础初始化 */
    BSP_Init();

    /* 2. 插件硬件绑定与外设初始化 */
#if APP_CFG_ENABLE_SHOW_TASK
    MID_TM1650_Init();
#endif

#if APP_CFG_ENABLE_KEY_TASK
    MID_KEY_HardwareBinding();
#endif

#if APP_CFG_ENABLE_SIGNAL_TASK
    MID_SIGNAL_HardwareBinding();
#endif

    /* 3. 参数数据持久化初始化 */
    APP_Data_Init();

    /* 4. 任务按需创生 */
#if APP_CFG_ENABLE_SHOW_TASK
    xTaskCreate(APP_ShowTask, "APP_Show", APP_CFG_STACK_SHOW, NULL, APP_CFG_PRIO_SHOW, NULL);
#endif

#if APP_CFG_ENABLE_KEY_TASK
    xTaskCreate(MID_Key_ScanTask, "MID_KeyScan", APP_CFG_STACK_KEY, NULL, APP_CFG_PRIO_KEY, NULL);
#endif

#if APP_CFG_ENABLE_SIGNAL_TASK
    xTaskCreate(MID_Signal_ScanTask, "MID_SigScan", APP_CFG_STACK_SIGNAL, NULL, APP_CFG_PRIO_SIGNAL, NULL);
#endif

#if APP_CFG_ENABLE_DATA_SAVE_TASK
    xTaskCreate(APP_Data_Task, "APP_Data", APP_CFG_STACK_DATA, NULL, APP_CFG_PRIO_DATA, NULL);
#endif

#if APP_CFG_ENABLE_MENU_TASK
    xTaskCreate(APP_MenuTask, "APP_Menu", APP_CFG_STACK_MENU, NULL, APP_CFG_PRIO_MENU, NULL);
#endif

    Debug_Printf("[SYS] STM32F103 Vertical Plugins Initialized Successfully!\r\n");
}
