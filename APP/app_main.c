/**
 * @file    app_main.c
 * @brief   2026-544 智能压感幻彩灯球 - 应用层总初始化与任务自举入口
 */

#include "app_main.h"
#include "bsp_main.h"
#include "app_fsr.h"
#include "app_ble_proto.h"
#include "app_battery.h"
#include "app_process.h"

#if PLUG_ENABLE_STORAGE
#include "app_Data.h"
#endif

#include "FreeRTOS.h"
#include "task.h"

/* 上电稳定就绪标志 (在 APP_Init 延时结束后置 true) */
static volatile bool s_startup_ready = false;

/**
 * @brief  应用层总初始化与各模块自举入口（在 FreeRTOS 引导任务中运行）
 * @param  无
 * @retval 无
 */
void APP_Init(void)
{
    s_startup_ready = false;

    /* 1. 硬件板级基座初始化 (GPIO / 灯带 DMA / 压感 ADC / 蓝牙 USART1 DMA) */
    BSP_Init();

    /* 2. 参数持久化存储初始化 (装载 Flash 末页配置，创建后台落盘任务) */
#if PLUG_ENABLE_STORAGE
    APP_Data_Init();
#endif

    /* 3. 10 路压感分时采样、双型号克数换算与事件缓存任务初始化 */
    APP_FSR_Init();

    /* 4. 蓝牙透传接收与协议任务初始化 (绑定 USART1 DMA 中断通知) */
    APP_BLE_Init();

    /* 5. 电池电量与 SW6106 充放电后台监控任务初始化 */
    APP_Battery_Init();

    /* 6. 主业务调度任务初始化 */
    APP_Process_Init();

    /* 6. 等待上电电源与外设稳定后放开业务运行 */
    vTaskDelay(pdMS_TO_TICKS(APP_CFG_STARTUP_DELAY_MS));
    s_startup_ready = true;
}

/**
 * @brief  查询系统上电稳定延时是否已完成
 * @param  无
 * @retval true-系统已稳定就绪; false-仍处于上电稳定等待期
 */
bool APP_Startup_IsReady(void)
{
    return s_startup_ready;
}
