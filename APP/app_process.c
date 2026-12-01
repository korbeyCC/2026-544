/**
 * @file    app_process.c
 * @brief   2026-544 主业务控制与灯光调度任务实现 (阶段 1 精简基座)
 */

#include "app_process.h"
#include "app_main.h"
#include "FreeRTOS.h"
#include "task.h"

/* 主业务任务声明 */
static void APP_Process_Task(void *pvParameters);

/**
 * @brief  初始化主业务控制模块并创建 50Hz 核心调度任务
 * @param  无
 * @retval 无
 */
void APP_Process_Init(void)
{
    xTaskCreate(APP_Process_Task,
                "APP_Process",
                APP_CFG_STACK_PROCESS,
                NULL,
                APP_CFG_PRIO_PROCESS,
                NULL);
}

/**
 * @brief  主业务周期调度任务 (每 20ms 执行一帧)
 * @param  pvParameters: 任务创建透传参数 (未使用)
 * @retval 无
 */
static void APP_Process_Task(void *pvParameters)
{
    (void)pvParameters;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        if (APP_Startup_IsReady()) {
            /* 阶段 1 基座占位：阶段 2 起接入灯带测试与核心灯光引擎 */
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CFG_PROCESS_PERIOD_MS));
    }
}
