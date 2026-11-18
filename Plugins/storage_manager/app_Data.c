/**
 * @file    app_Data.c
 * @brief   系统参数持久化存储插件实现 (自闭环任务创生 + PVD 掉电保护)
 */

#include "app_Data.h"
#include "mid_FLASH.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

APP_DATA_HandleTypeDef app_data;
volatile uint8_t       EEPROMSet   = 0;
volatile bool          g_sys_ready = false;

void APP_Data_Init(void)
{
    uint32_t addr = MID_FLASH_AddressTransition(0);
    MID_FLASH_ReadData(&addr, sizeof(APP_DATA_HandleTypeDef), (uint16_t *)&app_data);

    /* 校验魔数与版本号，若未初始化或版本不匹配则自动加载出厂默认值 */
    if (app_data.magic_number != APP_CFG_DATA_MAGIC_NUMBER ||
        app_data.struct_version != APP_CFG_DATA_STRUCT_VERSION) {
        APP_Data_ResetDefault();
    }

#if APP_CFG_ENABLE_PVD_PROTECT
    /* 硬件 PVD (可编程电压监测器) 配置使能 (2.6V 阈值，电容余电紧急存盘) */
    PWR_PVDTypeDef getConfigPVD;
    getConfigPVD.PVDLevel = PWR_PVDLEVEL_4; /* 2.6V */
    getConfigPVD.Mode     = PWR_PVD_MODE_IT_RISING;
    HAL_PWR_ConfigPVD(&getConfigPVD);
    HAL_PWR_EnablePVD();
#endif

    g_sys_ready = true;

    /* 插件自闭环创生参数持久化守护任务 */
    xTaskCreate(APP_Data_Task, "APP_Data", APP_CFG_STACK_DATA, NULL, APP_CFG_PRIO_DATA, NULL);
}

void APP_Data_ResetDefault(void)
{
    memset(&app_data, 0, sizeof(app_data));
    app_data.magic_number   = APP_CFG_DATA_MAGIC_NUMBER;
    app_data.struct_version = APP_CFG_DATA_STRUCT_VERSION;
    app_data.param_1        = 1000; /* 默认参数 1 */
    app_data.param_2        = 500;  /* 默认参数 2 */
    app_data.param_3        = 0;    /* 默认参数 3 */
    app_data.param_4        = 5;    /* 默认参数 4 */
    app_data.param_5        = 350;  /* 默认参数 5 */
    app_data.param_6        = 10;   /* 默认参数 6 */
    app_data.param_7        = 1;    /* 默认参数 7 */
    app_data.param_8        = 100;  /* 默认参数 8 */

    APP_Data_Storage();
}

void APP_Data_Storage(void)
{
    __disable_irq();

    uint32_t base_addr   = MID_FLASH_AddressTransition(0);
    uint32_t target_addr = base_addr;

    MID_FLASH_Unlock();
    MID_FLASH_ErasePage(base_addr);
    MID_FLASH_WrithData(&target_addr, sizeof(APP_DATA_HandleTypeDef), (uint16_t *)&app_data);
    MID_FLASH_Lock();

    __enable_irq();
}

void APP_Data_Task(void *pvParameters)
{
    (void)pvParameters;
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();

    while (1) {
        if (EEPROMSet == 1) {
            APP_Data_Storage();
            EEPROMSet = 0;
        }
        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(APP_CFG_DATA_CHECK_PERIOD_MS));
    }
}

#if APP_CFG_ENABLE_PVD_PROTECT
/**
 * @brief  PVD 掉电中断回调函数
 * @note   在单片机电源掉电瞬间触发，利用滤波电容余电快速将数据固化至 Flash
 */
void HAL_PWR_PVDCallback(void)
{
    static uint8_t s_pvd_locked = 0;
    if (s_pvd_locked) return;

    /* 双保险一：确认 PVDO 标志置位 (VDD 确实低于 2.6V)，过滤上电爬坡虚假触发 */
    if (__HAL_PWR_GET_FLAG(PWR_FLAG_PVDO) != RESET) {
        /* 双保险二：确认系统已完成上电初始化，防止零数据覆盖 Flash */
        if (g_sys_ready) {
            s_pvd_locked = 1;
            APP_Data_Storage();
        }
    }
}
#endif
