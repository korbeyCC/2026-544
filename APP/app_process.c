/**
 * @file    app_process.c
 * @brief   2026-544 主业务控制与灯光调度任务实现 (阶段 2.1 灯带驱动已验证基座)
 * @note    2026-12-02 硬件实测发现：客户寄来的当前测试灯带横向各列 DIN 为并联、
 *          仅单列纵向 10 颗灯珠串联；后续需与客户确认正式球体灯带是否为 150 颗全串联，
 *          或按实际灯珠拓扑调整灯带选型与驱动参数。
 */

#include "app_process.h"
#include "app_main.h"
#include "bsp_ws2812.h"
#include "FreeRTOS.h"
#include "task.h"

/* =============================================================================
 * 1. 阶段 2.1 灯带验证测试开关与参数
 *    0: 默认空闲待机（上电开启灯带供电并清零全黑，等待接入后续压感/交互逻辑）
 *    1: 流水灯顺序观测模式（按物理索引推进，可通过 APP_CHASE_LED_COUNT 设 10 或 150）
 *    2: 仅点亮第 0 颗灯珠（示波器抓取 0/1 码元波形测试）
 * ============================================================================= */
#define APP_TEST_LED_MODE     0u
#define APP_CHASE_LED_COUNT   10u /* 实测当前并联灯带单列仅 10 颗串联，全串时改为 BSP_WS2812_LED_COUNT */
#define APP_CHASE_STEP_TICKS  5u  /* 5 × 20ms = 100ms 走 1 颗灯珠 */
#define APP_CHASE_PAUSE_STEPS 3u  /* 每圈结束后停顿 3 步 = 300ms 全灭标识起点 */
#define APP_CHASE_HEAD_BRI    48u /* 主点安全低亮度 */
#define APP_CHASE_TAIL1_BRI   16u /* 第 1 节拖尾亮度 */
#define APP_CHASE_TAIL2_BRI   5u  /* 第 2 节拖尾亮度 */

/* 主业务任务声明 */
static void APP_Process_Task(void *pvParameters);

#if (APP_TEST_LED_MODE == 1u)
/**
 * @brief  按灯珠所属列序号 (每 10 颗一列) 计算红/绿/蓝循环测试色
 * @param  phys_idx: 物理灯珠编号 (0 ~ BSP_WS2812_LED_COUNT - 1)
 * @param  bri     : 基准亮度 (0 ~ 255)
 * @param  is_head : true 表示为主点，在每列首颗 (idx % 10 == 0) 附加微白标记
 * @param  r       : 输出红色通道指针
 * @param  g       : 输出绿色通道指针
 * @param  b       : 输出蓝色通道指针
 * @retval 无
 */
static void App_ChaseCalcColor(uint16_t phys_idx, uint8_t bri, bool is_head,
                               uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint8_t col_mod = (uint8_t)((phys_idx / 10u) % 3u);
    uint8_t mark    = (is_head && (phys_idx % 10u == 0u)) ? (uint8_t)(bri / 3u) : 0u;

    *r = mark;
    *g = mark;
    *b = mark;

    if (col_mod == 0u) {
        *r = bri;
    } else if (col_mod == 1u) {
        *g = bri;
    } else {
        *b = bri;
    }
}

/**
 * @brief  渲染并刷新一帧流水灯顺序观测画面
 * @param  step_idx: 当前步序号
 * @retval 无
 */
static void App_ChaseRenderFrame(uint16_t step_idx)
{
    uint8_t r, g, b;

    BSP_WS2812_ClearAll();

    if (step_idx < APP_CHASE_LED_COUNT) {
        App_ChaseCalcColor(step_idx, APP_CHASE_HEAD_BRI, true, &r, &g, &b);
        BSP_WS2812_SetPixel(step_idx, r, g, b);

        if (step_idx >= 1u) {
            App_ChaseCalcColor((uint16_t)(step_idx - 1u), APP_CHASE_TAIL1_BRI, false, &r, &g, &b);
            BSP_WS2812_SetPixel((uint16_t)(step_idx - 1u), r, g, b);
        }

        if (step_idx >= 2u) {
            App_ChaseCalcColor((uint16_t)(step_idx - 2u), APP_CHASE_TAIL2_BRI, false, &r, &g, &b);
            BSP_WS2812_SetPixel((uint16_t)(step_idx - 2u), r, g, b);
        }
    }

    (void)BSP_WS2812_Refresh();
}
#endif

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
    bool led_powered     = false;
#if (APP_TEST_LED_MODE == 1u)
    uint16_t chase_step = 0u;
    uint8_t tick_div    = 0u;
#endif

    for (;;) {
        if (APP_Startup_IsReady()) {
            if (!led_powered) {
                /* 系统就绪后按防倒灌时序开启灯带电源与数据输出 */
                BSP_WS2812_PowerOn();
                led_powered = true;
#if (APP_TEST_LED_MODE == 1u)
                tick_div   = 0u;
                chase_step = 0u;
                App_ChaseRenderFrame(chase_step);
#endif
            } else {
#if (APP_TEST_LED_MODE == 1u)
                tick_div++;
                if (tick_div >= APP_CHASE_STEP_TICKS) {
                    tick_div = 0u;
                    chase_step++;
                    if (chase_step >= (APP_CHASE_LED_COUNT + APP_CHASE_PAUSE_STEPS)) {
                        chase_step = 0u;
                    }
                    App_ChaseRenderFrame(chase_step);
                }
#elif (APP_TEST_LED_MODE == 2u)
                BSP_WS2812_ClearAll();
                BSP_WS2812_SetPixel(0u, 0x2Au, 0x55u, 0x18u);
                (void)BSP_WS2812_Refresh();
#else
                /* 默认基座：等待后续阶段接入核心灯光渲染引擎 */
#endif
            }
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CFG_PROCESS_PERIOD_MS));
    }
}
