/**
 * @file    app_main.c
 * @brief   应用层总初始化与三层垂直插件自举调度入口
 */

#include "app_main.h"
#include "bsp_main.h"
#include "mid_router.h"
#include "app_process.h"

#if PLUG_ENABLE_STORAGE
#include "app_Data.h"
#endif

#if PLUG_ENABLE_LED_RELAY
#include "mid_led.h"
#endif

#if PLUG_ENABLE_KEY_INPUT
#include "mid_Key.h"
#endif

#if PLUG_ENABLE_SIGNAL_INPUT
#include "mid_signal.h"
#endif

#if PLUG_ENABLE_DT_HMI
#include "app_Menu.h"
#include "mid_TM1650.h"
#endif

#if PLUG_ENABLE_TJC_HMI
#include "app_tjc.h"
#endif

#if PLUG_ENABLE_MODBUS
#include "mid_modbus.h"
#endif

#if PLUG_ENABLE_MODBUS_SLAVE
#include "mid_modbus_slave.h"
#endif

#if PLUG_ENABLE_MOTOR_CTRL
#include "mid_motor.h"
#endif

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <stdio.h>
#include <stdarg.h>

static volatile bool s_startup_ready = false;

#if PLUG_ENABLE_KEY_INPUT && PLUG_ENABLE_DT_HMI
/**
 * @brief  TM1650 按键扫描编码转标准按键位图适配器 (解耦 key_input 与 dt_hmi)
 */
static uint32_t App_ReadTm1650KeyMask(void)
{
    uint8_t  key_val = MID_TM1650_ReadKey();
    uint32_t mask    = 0;

    if (key_val == 84u)  mask |= (1UL << MID_KEY_ID_K1);
    if (key_val == 92u)  mask |= (1UL << MID_KEY_ID_K2);
    if (key_val == 100u) mask |= (1UL << MID_KEY_ID_K3);
    if (key_val == 108u) mask |= (1UL << MID_KEY_ID_K4);
    if (key_val == 76u)  mask |= (1UL << MID_KEY_ID_K5);
    if (key_val == 68u)  mask |= (1UL << MID_KEY_ID_K6);

    return mask;
}
#endif

#if APP_CFG_ENABLE_DEBUG_PRINT
static SemaphoreHandle_t xDebugMutex = NULL;

void Debug_Printf(const char *format, ...)
{
    if (xDebugMutex == NULL && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xDebugMutex = xSemaphoreCreateMutex();
    }

    char    buffer[256];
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

void Debug_SendData(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0u) return;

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

void APP_Init(void)
{
    s_startup_ready = false;

    /* =========================================================================
     * 第一层：系统底座与运行环境 (Infrastructure & Environment) —— 【搭建舞台】
     * ========================================================================= */
    BSP_Init();        /* 1. 板级硬件通用基座 */
    Sys_Router_Init(); /* 2. 三载体事件通信总线 */

    /* =========================================================================
     * 第二层：垂直业务功能插件自举流水线 (Vertical Plugins) —— 【登台演出】
     * ========================================================================= */
#if PLUG_ENABLE_LED_RELAY
    MID_LED_Init();
#endif

#if PLUG_ENABLE_STORAGE
    APP_Data_Init();
#endif

#if PLUG_ENABLE_SIGNAL_INPUT
    APP_Signal_Init();
#endif

#if PLUG_ENABLE_DT_HMI
    APP_DT_HMI_Init();
#endif

#if PLUG_ENABLE_TJC_HMI
    APP_TJC_Init();
#endif

#if PLUG_ENABLE_KEY_INPUT
#if PLUG_ENABLE_DT_HMI
    MID_Key_RegisterMaskReader(App_ReadTm1650KeyMask);
#endif
    APP_Key_Init();
#endif

    /* =========================================================================
     * 第三层：核心业务控制状态机 (区域 A 3 层 HSM) —— 【业务执行】
     * ========================================================================= */
    APP_Process_Init();

    /* 上电稳定延时: 各任务保持安全待机，待外设与传感器稳定后再放开控制与刷新 */
    vTaskDelay(pdMS_TO_TICKS(APP_CFG_STARTUP_DELAY_MS));
    s_startup_ready = true;

    Debug_Printf("[SYS] STM32F103 Vertical Plugins Bootstrapped Successfully!\r\n");
}

bool APP_Startup_IsReady(void)
{
    return s_startup_ready;
}

#if PLUG_ENABLE_MODBUS || PLUG_ENABLE_MODBUS_SLAVE
/**
 * @brief  HAL 串口空闲/接收完成中断回调桥接 (按注册表自动路由至 Modbus 主站 / 从站)
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    bool handled = false;
#if PLUG_ENABLE_MODBUS
    handled = MID_Modbus_OnRxEvent(huart, Size);
#endif
#if PLUG_ENABLE_MODBUS_SLAVE
    if (!handled) {
        handled = MID_ModbusSlave_OnRxEvent(huart, Size);
    }
#endif
    (void)handled;
}

/**
 * @brief  HAL 串口硬件错误中断回调桥接 (强 EMI 干扰下 ORE/NE/FE/PE 毫秒级自愈)
 * @note   Modbus 主站/从站托管串口按实例路由恢复；非 Modbus 串口兜底执行 SR->DR 硬件清错。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    bool handled = false;
#if PLUG_ENABLE_MODBUS
    handled = MID_Modbus_OnError(huart);
#endif
#if PLUG_ENABLE_MODBUS_SLAVE
    if (!handled) {
        handled = MID_ModbusSlave_OnError(huart);
    }
#endif
    if (!handled) {
#if PLUG_ENABLE_MODBUS
        MID_Modbus_CleanUartHardware(huart);
#elif PLUG_ENABLE_MODBUS_SLAVE
        MID_ModbusSlave_CleanUartHardware(huart);
#endif
    }
}
#endif
