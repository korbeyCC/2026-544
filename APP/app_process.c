/**
 * @file app_process.c
 * @brief   2026 - 544 主业务控制与 100Hz 灯光调度任务实现
 * @note    灯带硬件测试开关已统一收口至 app_cfg .h 的 APP_CFG_TEST_LED_MODE (受 APP_CFG_ENABLE_DEBUG_WATCH 总开关约束，发布态自动屏蔽测试逻辑)。 配合 app_cfg.h 中 APP_CFG_PROCESS_PERIOD_MS = 10u 运行在 100Hz。
 */
#include "app_process.h"
#include "app_main.h"
#include "app_light_engine.h"
#include "bsp_ws2812.h"
#include "FreeRTOS.h"
#include "task.h"

/* 主业务任务声明 */
static void APP_Process_Task(void *pvParameters);

/* =============================================================================
 * 硬件联调期灯带测试逻辑 (统一受 APP_CFG_TEST_LED_MODE 隔离)
 * ============================================================================= */
#if (APP_CFG_TEST_LED_MODE == 1u)
#define APP_CHASE_LED_COUNT 10u /* 实测当前测试样带单列 10 颗串联，全串时改 BSP_WS2812_LED_COUNT */
#define APP_CHASE_STEP_MS 100u  /* 每 100ms 走 1 颗灯珠 (自适应 50Hz / 100Hz 周期) */
#define APP_CHASE_STEP_TICKS                                                                       \
    ((APP_CHASE_STEP_MS + APP_CFG_PROCESS_PERIOD_MS - 1u) / APP_CFG_PROCESS_PERIOD_MS)
#define APP_CHASE_PAUSE_STEPS 3u /* 每圈结束后停顿 300ms 全灭标识起点 */
#define APP_CHASE_HEAD_BRI 48u   /* 主点安全低亮度 */
#define APP_CHASE_TAIL1_BRI 16u  /* 第 1 节拖尾亮度 */
#define APP_CHASE_TAIL2_BRI 5u   /* 第 2 节拖尾亮度 */

/**
 * @brief   按灯珠所属列序号(每 10 颗一列) 计算红 / 绿 / 蓝循环测试色
 * @param   phys_idx: 物理灯珠编号
 * @param   bri: 基准亮度(0 ~255)
 * @param   is_head: true 表示为主点，在每列首颗(idx % 10 == 0) 附加微白标记
 * @param   r: 输出红色通道指针
 * @param   g: 输出绿色通道指针
 * @param   b: 输出蓝色通道指针
 * @retval  无
 */
static void App_ChaseCalcColor(uint16_t phys_idx, uint8_t bri, bool is_head, uint8_t *r, uint8_t *g,
                               uint8_t *b) {
    uint8_t col_mod = (uint8_t)((phys_idx / 10u) % 3u);
    uint8_t mark = (is_head && (phys_idx % 10u == 0u)) ? (uint8_t)(bri / 3u) : 0u;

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
 * @brief   渲染并刷新一帧流水灯顺序观测画面
 * @param   step_idx: 当前步序号
 * @retval  无
 */
static void App_ChaseRenderFrame(uint16_t step_idx) {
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
#endif /* APP_CFG_TEST_LED_MODE == 1u */

/* =============================================================================
 * 主业务初始化与 100Hz 调度任务
 * ============================================================================= */

/**
 * @brief   初始化主业务控制模块并创建 100Hz 核心调度任务
 * @param   无
 * @retval  无
 */
void APP_Process_Init(void) {
    /* 初始化 100Hz 四层球面灯光渲染引擎 */
    APP_LightEngine_Init();

    xTaskCreate(APP_Process_Task, "APP_Process", APP_CFG_STACK_PROCESS, NULL, APP_CFG_PRIO_PROCESS,
                NULL);
}

/**
 * @brief   主业务周期调度任务(按 APP_CFG_PROCESS_PERIOD_MS = 10ms / 100Hz 执行一帧)
 * @param   pvParameters: 任务创建透传参数(未使用)
 * @retval  无
 */
static void APP_Process_Task(void *pvParameters) {
    (void)pvParameters;
    TickType_t last_wake = xTaskGetTickCount();
    bool led_powered = false;
#if (APP_CFG_TEST_LED_MODE == 1u)
    uint16_t chase_step = 0u;
    uint8_t tick_div = 0u;
#endif

    for (;;) {
        if (APP_Startup_IsReady()) {
            if (!led_powered) {
                /* 系统就绪后按防倒灌时序开启灯带电源与数据输出 */
                BSP_WS2812_PowerOn();
                led_powered = true;
#if (APP_CFG_TEST_LED_MODE == 1u)
                tick_div = 0u;
                chase_step = 0u;
                App_ChaseRenderFrame(chase_step);
#endif
            } else {
#if (APP_CFG_TEST_LED_MODE == 1u)
                tick_div++;
                if (tick_div >= APP_CHASE_STEP_TICKS) {
                    tick_div = 0u;
                    chase_step++;
                    if (chase_step >= (APP_CHASE_LED_COUNT + APP_CHASE_PAUSE_STEPS)) {
                        chase_step = 0u;
                    }
                    App_ChaseRenderFrame(chase_step);
                }
#elif (APP_CFG_TEST_LED_MODE == 2u)
                BSP_WS2812_ClearAll();
                BSP_WS2812_SetPixel(0u, 0x2Au, 0x55u, 0x18u);
                (void)BSP_WS2812_Refresh();
#else
                /* 正常业务态：每 10ms (100Hz) 推进四层球面灯光引擎并异步刷屏 */
                APP_LightEngine_Tick20ms();
#endif
            }
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CFG_PROCESS_PERIOD_MS));
    }
}
