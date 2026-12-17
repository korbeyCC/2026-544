/**
 * @file    app_battery.c
 * @brief   2026-544 电池电量与充放电状态后台监控任务实现 (基于 SW6106)
 * @details 运行在最低优先级 (APP_CFG_PRIO_SYSMON = 1)，每 500ms 通过软件 I2C 轮询一次 SW6106，
 *          带 3 次连续 NACK 防抖离线判定，绝不阻塞灯带 50Hz 渲染、压感扫描与蓝牙解析。
 */

#include "app_battery.h"
#include "app_main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* =============================================================================
 * 1. 运行状态
 * ============================================================================= */

static BSP_SW6106_Info_t s_batt_info;
static uint8_t s_consec_err = 0u;

#if APP_CFG_ENABLE_DEBUG_WATCH
APP_Battery_DebugView_t g_batt_debug;
volatile uint8_t g_batt_key_pulse_cmd = 0u;
#endif

/* 任务声明 */
static void APP_Battery_Task(void *pvParameters);

/* =============================================================================
 * 2. 对外公开 API 与低优先级轮询任务
 * ============================================================================= */

/**
 * @brief  初始化电池监控模块并创建低优先级 SW6106 轮询任务
 * @param  无
 * @retval 无
 */
void APP_Battery_Init(void)
{
    memset(&s_batt_info, 0, sizeof(s_batt_info));
    s_batt_info.online  = false;
    s_batt_info.soc_pct = 0xFFu;
    s_consec_err        = 0u;

#if APP_CFG_ENABLE_DEBUG_WATCH
    memset(&g_batt_debug, 0, sizeof(g_batt_debug));
    g_batt_debug.info    = s_batt_info;
    g_batt_key_pulse_cmd = 0u;
#endif

    xTaskCreate(APP_Battery_Task,
                "APP_Batt",
                APP_CFG_STACK_SYSMON,
                NULL,
                APP_CFG_PRIO_SYSMON,
                NULL);
}

/**
 * @brief  线程安全地获取最新电池与充电状态快照
 * @param  out: 输出状态结构体指针
 * @retval 无
 */
void APP_Battery_GetInfo(BSP_SW6106_Info_t *out)
{
    if (out == NULL) {
        return;
    }

    taskENTER_CRITICAL();
    memcpy(out, &s_batt_info, sizeof(BSP_SW6106_Info_t));
    taskEXIT_CRITICAL();
}

/**
 * @brief  SW6106 电池与充电状态后台轮询任务 (每 500ms 刷新一次)
 * @param  pvParameters: 未使用
 * @retval 无
 */
static void APP_Battery_Task(void *pvParameters)
{
    (void)pvParameters;
    TickType_t last_wake   = xTaskGetTickCount();
    bool       pd_cfg_done = false;

    for (;;) {
        if (APP_Startup_IsReady()) {
#if APP_CFG_ENABLE_DEBUG_WATCH
            /* 响应 Keil Watch 手动模拟短按 SW_KEY 唤醒 SW6106 */
            if (g_batt_key_pulse_cmd != 0u) {
                g_batt_key_pulse_cmd = 0u;
                BSP_SW6106_KeyPulse(APP_BATT_KEY_PULSE_MS);
            }
#endif

            /* 首次上线或离线唤醒后自动补开 PD 总使能 (0x24[3]) 与 PD Sink 使能 (0x5F[1]) */
            if (!pd_cfg_done) {
                if (BSP_SW6106_EnsurePdSinkEnabled()) {
                    pd_cfg_done = true;
                }
            }

            BSP_SW6106_Info_t snap;
#if APP_CFG_ENABLE_DEBUG_WATCH
            BSP_SW6106_RawRegs_t raw;
            bool ok = BSP_SW6106_ReadAll(&snap, &raw);
#else
            bool ok = BSP_SW6106_ReadAll(&snap, NULL);
#endif
            if (ok) {
                s_consec_err = 0u;
                taskENTER_CRITICAL();
                s_batt_info = snap;
                taskEXIT_CRITICAL();

#if APP_CFG_ENABLE_DEBUG_WATCH
                g_batt_debug.info     = snap;
                g_batt_debug.raw_regs = raw;
                if (raw.chip_model == (uint8_t)BSP_PMIC_CHIP_SW6201S) {
                    /* SW6201S 快充使能位低有效: 0x1B[3]=0(C口输入快充开), 0x1C[4]=0(PD Sink开) */
                    g_batt_debug.pd_en      = ((raw.reg_cfg_a & (1u << 3)) == 0u) ? 1u : 0u;
                    g_batt_debug.pd_sink_en = ((raw.reg_cfg_b & (1u << 4)) == 0u) ? 1u : 0u;
                } else {
                    /* SW6106 快充使能位高有效: 0x24[3]=1(PD总使能), 0x5F[1]=1(PD Sink开) */
                    g_batt_debug.pd_en      = ((raw.reg_cfg_a & (1u << 3)) != 0u) ? 1u : 0u;
                    g_batt_debug.pd_sink_en = ((raw.reg_cfg_b & (1u << 1)) != 0u) ? 1u : 0u;
                }
                g_batt_debug.poll_ok_cnt++;
#endif
            } else {
                if (s_consec_err < 255u) {
                    s_consec_err++;
                }
                if (s_consec_err >= APP_BATT_OFFLINE_ERR_TH) {
                    pd_cfg_done = false; /* 离线/深度休眠后，下次重连重新探测芯片并补开配置 */
                    BSP_SW6106_ResetChipDetect();
                    taskENTER_CRITICAL();
                    s_batt_info = snap; /* online = false, soc_pct = 0xFF */
                    taskEXIT_CRITICAL();

#if APP_CFG_ENABLE_DEBUG_WATCH
                    g_batt_debug.info       = snap;
                    memset(&g_batt_debug.raw_regs, 0, sizeof(g_batt_debug.raw_regs));
                    g_batt_debug.pd_en      = 0u;
                    g_batt_debug.pd_sink_en = 0u;
#endif
                }
#if APP_CFG_ENABLE_DEBUG_WATCH
                g_batt_debug.poll_err_cnt++;
#endif
            }

#if APP_CFG_ENABLE_DEBUG_WATCH
            g_batt_debug.irq_pin_level = BSP_GPIO_Read(BSP_SW_IRQ_PORT, BSP_SW_IRQ_PIN) ? 1u : 0u;
#endif
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CFG_BATT_POLL_PERIOD_MS));
    }
}
