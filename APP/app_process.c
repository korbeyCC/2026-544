/**
 * @file    app_process.c
 * @brief   区域 A (控制域 3 层 HSM) 核心状态机模板实现
 * @note    架构演示说明：
 *          - 顶层安全通道 (SYS_CH_C): 通过 xTaskNotify 32 位位图毫秒级捕获硬件安全事件并锁存 FAULT；
 *          - 普通控制通道 (SYS_CH_A): 通过 xQueue 按 1ms 节拍消费按键、开关信号与 HMI 控制请求；
 *          - 显示协同通道 (SYS_CH_B): 通过 Process_PostDisplayPage() 向 B 域发布页面/报警状态变迁。
 */

#include "app_process.h"
#include "app_main.h"
#include "mid_router.h"

#if PLUG_ENABLE_LED_RELAY
#include "mid_led.h"
#endif

#if PLUG_ENABLE_SIGNAL_INPUT
#include "mid_signal.h"
#endif

#if PLUG_ENABLE_KEY_INPUT
#include "mid_Key.h"
#endif

#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

/* =============================================================================
 * 1. 静态私有状态机控制块 (区域 A 3 层 HSM 状态)
 * ============================================================================= */
#define ALARM_BIT(code) (1u << (uint16_t)(code))

#ifndef PROCESS_OUTPUT_COUNT
#define PROCESS_OUTPUT_COUNT 4u
#endif

static Sys_Control_Status_t s_ctrl_status = {
    .topStatus = SYS_CTRL_TOP_RUN,
    .subStatus = {
        .mode       = SYS_CTRL_RUN_IDLE,
        .autoStatus = { .step = 0 },
    },
};

static uint16_t s_alarm_mask = 0;
static bool     s_manual_outputs[PROCESS_OUTPUT_COUNT];

static Process_Status_t s_proc_status = {
    .state       = PROCESS_ST_IDLE,
    .countdown_s = 0,
    .is_running  = false,
};

static uint32_t s_step_ticks        = 0;
static char     s_state_text[64]    = "IDLE";

static void APP_Process_Task(void *pvParameters);

/* =============================================================================
 * 2. 内部辅助原语 (输出安全切断与 B 域切页发布)
 * ============================================================================= */

static void Process_AllOutputsOff(void)
{
    for (uint8_t i = 0; i < PROCESS_OUTPUT_COUNT; i++) {
        s_manual_outputs[i] = false;
    }
#if PLUG_ENABLE_LED_RELAY
    MID_LED_AllOff();
#endif
}

static void Process_PostDisplayPage(Sys_Display_Top_t top, uint8_t sub_page)
{
    Sys_Event_t evt;
    memset(&evt, 0, sizeof(evt));
    evt.source              = SYS_EVT_SRC_DISP_PAGE;
    evt.ch_id               = SYS_CH_B;
    evt.tjc_page.top_status = (uint8_t)top;
    evt.tjc_page.sub_page   = sub_page;
    (void)Sys_Router_Dispatch(&evt);
}

static void Process_ToggleManualOutput(uint8_t out_channel)
{
    if (out_channel >= PROCESS_OUTPUT_COUNT) {
        return;
    }
    bool next = !s_manual_outputs[out_channel];
    s_manual_outputs[out_channel] = next;
#if PLUG_ENABLE_LED_RELAY
    MID_LED_Write((MID_LED_ID)out_channel, next);
#endif
}

/* =============================================================================
 * 3. 只读状态查询接口
 * ============================================================================= */

const Process_Status_t *APP_Process_GetStatus(void)
{
    return &s_proc_status;
}

const Sys_Control_Status_t *APP_Process_GetCtrlStatus(void)
{
    return &s_ctrl_status;
}

Sys_Fault_Code_t APP_Process_GetAlarmCode(void)
{
    if (s_alarm_mask & ALARM_BIT(SYS_FAULT_CODE_EXT_ERR))  return SYS_FAULT_CODE_EXT_ERR;
    if (s_alarm_mask & ALARM_BIT(SYS_FAULT_CODE_SENSOR))   return SYS_FAULT_CODE_SENSOR;
    if (s_alarm_mask & ALARM_BIT(SYS_FAULT_CODE_OVERHEAT)) return SYS_FAULT_CODE_OVERHEAT;
    if (s_alarm_mask & ALARM_BIT(SYS_FAULT_CODE_COMM))     return SYS_FAULT_CODE_COMM;
    return SYS_FAULT_CODE_NONE;
}

bool APP_Process_GetManualOutput(uint8_t out_channel)
{
    if (out_channel >= PROCESS_OUTPUT_COUNT ||
        s_ctrl_status.topStatus != SYS_CTRL_TOP_RUN ||
        s_ctrl_status.subStatus.mode != SYS_CTRL_RUN_MANUAL) {
        return false;
    }
    return s_manual_outputs[out_channel];
}

const char *APP_Process_GetStateText(void)
{
    return s_state_text;
}

/* =============================================================================
 * 4. 区域 A HSM 状态迁移原语
 * ============================================================================= */

bool APP_Process_Start(void)
{
    if (s_ctrl_status.topStatus != SYS_CTRL_TOP_RUN ||
        s_alarm_mask != 0u ||
        s_ctrl_status.subStatus.mode != SYS_CTRL_RUN_IDLE ||
        s_proc_status.is_running) {
        return false;
    }

    s_ctrl_status.subStatus.mode            = SYS_CTRL_RUN_AUTO;
    s_ctrl_status.subStatus.autoStatus.step = 1u;
    s_proc_status.is_running                = true;
    s_proc_status.state                     = PROCESS_ST_PREPARE;
    s_proc_status.countdown_s               = 5u;
    s_step_ticks                            = 5000u;

    snprintf(s_state_text, sizeof(s_state_text), "AUTO:PREPARE");
    Process_PostDisplayPage(SYS_DISPLAY_MAIN, 0);
    return true;
}

void APP_Process_Stop(void)
{
    Process_AllOutputsOff();
    s_proc_status.state                     = PROCESS_ST_IDLE;
    s_proc_status.countdown_s               = 0;
    s_proc_status.is_running                = false;
    s_step_ticks                            = 0;
    s_ctrl_status.subStatus.autoStatus.step = 0;
    snprintf(s_state_text, sizeof(s_state_text), "IDLE");
}

static void Process_EnterRunMode(Sys_Ctrl_Run_Sub_t target_mode)
{
    if (s_ctrl_status.topStatus != SYS_CTRL_TOP_RUN) {
        return;
    }

    APP_Process_Stop();
    s_ctrl_status.subStatus.mode            = target_mode;
    s_ctrl_status.subStatus.autoStatus.step = 0;

    switch (target_mode) {
        case SYS_CTRL_RUN_SETTING:
            snprintf(s_state_text, sizeof(s_state_text), "SETTING");
            Process_PostDisplayPage(SYS_DISPLAY_SETTING, 1u);
            break;
        case SYS_CTRL_RUN_MANUAL:
            snprintf(s_state_text, sizeof(s_state_text), "MANUAL");
            Process_PostDisplayPage(SYS_DISPLAY_MANUAL, 0);
            break;
        case SYS_CTRL_RUN_IDLE:
        default:
            snprintf(s_state_text, sizeof(s_state_text), "IDLE");
            Process_PostDisplayPage(SYS_DISPLAY_MAIN, 0);
            break;
    }
}

static void Process_EnterFault(Sys_Fault_Code_t code)
{
    if (code != SYS_FAULT_CODE_NONE) {
        s_alarm_mask |= ALARM_BIT(code);
    }

    APP_Process_Stop();
    s_ctrl_status.topStatus                 = SYS_CTRL_TOP_FAULT;
    s_ctrl_status.subStatus.mode            = SYS_CTRL_RUN_IDLE;
    s_ctrl_status.subStatus.autoStatus.step = 0;

    snprintf(s_state_text, sizeof(s_state_text), "FAULT:%u", (unsigned)APP_Process_GetAlarmCode());
    Process_PostDisplayPage(SYS_DISPLAY_FAULT, (uint8_t)APP_Process_GetAlarmCode());
}

static void Process_TryClearFault(void)
{
    if (s_ctrl_status.topStatus != SYS_CTRL_TOP_FAULT) {
        return;
    }

#if PLUG_ENABLE_SIGNAL_INPUT
    /* 硬件安全输入物理引脚仍处于有效报警态时，拒绝消警 */
    if (MID_Signal_ReadPhysActive(SIGNAL_ID_SAFETY_ERR)) {
        return;
    }
#endif

    s_alarm_mask                            = 0;
    s_ctrl_status.topStatus                 = SYS_CTRL_TOP_RUN;
    s_ctrl_status.subStatus.mode            = SYS_CTRL_RUN_IDLE;
    s_ctrl_status.subStatus.autoStatus.step = 0;
    Process_AllOutputsOff();

    snprintf(s_state_text, sizeof(s_state_text), "IDLE");
    Process_PostDisplayPage(SYS_DISPLAY_MAIN, 0);
}

/* =============================================================================
 * 5. 顶层安全通道 C 解码与输入事件判定辅助
 * ============================================================================= */

static void Process_HandleSafetyNotify(const Sys_Event_t *p_evt)
{
    uint32_t mask = p_evt->raw.param;

#if PLUG_ENABLE_SIGNAL_INPUT
    if (mask & SYS_NOTIFY_BIT(SYS_EVT_SRC_SIGNAL, SIGNAL_ID_SAFETY_ERR, MID_SIGNAL_EVT_TRIGGER)) {
        Process_EnterFault(SYS_FAULT_CODE_EXT_ERR);
    }
#endif
    if (mask & SYS_NOTIFY_BIT(SYS_EVT_SRC_FAULT, SYS_FAULT_CODE_SENSOR, MID_FAULT_EVT_TRIGGER)) {
        Process_EnterFault(SYS_FAULT_CODE_SENSOR);
    }
    if (mask & SYS_NOTIFY_BIT(SYS_EVT_SRC_FAULT, SYS_FAULT_CODE_OVERHEAT, MID_FAULT_EVT_TRIGGER)) {
        Process_EnterFault(SYS_FAULT_CODE_OVERHEAT);
    }
    if (mask & SYS_NOTIFY_BIT(SYS_EVT_SRC_FAULT, SYS_FAULT_CODE_EXT_ERR, MID_FAULT_EVT_TRIGGER)) {
        Process_EnterFault(SYS_FAULT_CODE_EXT_ERR);
    }
    if (mask & SYS_NOTIFY_BIT(SYS_EVT_SRC_FAULT, SYS_FAULT_CODE_COMM, MID_FAULT_EVT_TRIGGER)) {
        Process_EnterFault(SYS_FAULT_CODE_COMM);
    }
}

static bool Process_IsStartRequest(const Sys_Event_t *p_evt)
{
#if PLUG_ENABLE_SIGNAL_INPUT
    if (p_evt->source == SYS_EVT_SRC_SIGNAL &&
        p_evt->signal.id == SIGNAL_ID_EXT_START &&
        p_evt->signal.event_type == MID_SIGNAL_EVT_TRIGGER) {
        return true;
    }
#endif
    if (p_evt->source == SYS_EVT_SRC_HMI_BTN &&
        p_evt->tjc_btn.is_press &&
        p_evt->tjc_btn.user_id == SYS_HMI_KEY_START) {
        return true;
    }
    return false;
}

static bool Process_IsStopRequest(const Sys_Event_t *p_evt)
{
#if PLUG_ENABLE_SIGNAL_INPUT
    if (p_evt->source == SYS_EVT_SRC_SIGNAL &&
        p_evt->signal.id == SIGNAL_ID_EXT_STOP &&
        p_evt->signal.event_type == MID_SIGNAL_EVT_TRIGGER) {
        return true;
    }
#endif
    if (p_evt->source == SYS_EVT_SRC_HMI_BTN &&
        p_evt->tjc_btn.is_press &&
        p_evt->tjc_btn.user_id == SYS_HMI_KEY_STOP) {
        return true;
    }
    return false;
}

/* =============================================================================
 * 6. 初始化与 FreeRTOS 1ms 调度任务
 * ============================================================================= */

void APP_Process_Init(void)
{
    (void)Sys_Router_RegisterQueue(SYS_CH_A, 8);

    s_alarm_mask                            = 0;
    s_ctrl_status.topStatus                 = SYS_CTRL_TOP_RUN;
    s_ctrl_status.subStatus.mode            = SYS_CTRL_RUN_IDLE;
    s_ctrl_status.subStatus.autoStatus.step = 0;

    s_proc_status.state       = PROCESS_ST_IDLE;
    s_proc_status.countdown_s = 0;
    s_proc_status.is_running  = false;
    Process_AllOutputsOff();

    TaskHandle_t proc_task_handle = NULL;
    xTaskCreate(APP_Process_Task, "APP_Process",
                APP_CFG_STACK_PROCESS, NULL, APP_CFG_PRIO_PROCESS, &proc_task_handle);
    (void)Sys_Router_RegisterNotify(SYS_CH_C, proc_task_handle);
}

static void APP_Process_Task(void *pvParameters)
{
    (void)pvParameters;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        /* 上电稳定延时期间保持安全待机，不消费输入事件 */
        if (!APP_Startup_IsReady()) {
            Process_AllOutputsOff();
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CFG_PROCESS_PERIOD_MS));
            continue;
        }

        /* 1. [顶层安全通道 SYS_CH_C] 消费 1A+1B 并发安全通知位图 */
        Sys_Event_t safety_evt;
        if (Sys_Router_Poll(SYS_CH_C, &safety_evt)) {
            Process_HandleSafetyNotify(&safety_evt);
        }

        /* 2. [普通交互通道 SYS_CH_A] 消费队列交互事件 */
        Sys_Event_t evt;
        bool        has_evt = Sys_Router_Poll(SYS_CH_A, &evt);

        /* =====================================================================
         * 3. 区域 A 3 层 HSM (顶层域 -> 运行子模式 -> 自动步序)
         * ===================================================================== */
        if (s_ctrl_status.topStatus == SYS_CTRL_TOP_FAULT) {
            /* ---------------- [HSM 第 1 层: 故障锁定域] ---------------- */
            if (s_proc_status.is_running) {
                APP_Process_Stop();
            }

            if (has_evt) {
                bool reset_req =
                    (evt.source == SYS_EVT_SRC_HMI_BTN &&
                     !evt.tjc_btn.is_press &&
                     evt.tjc_btn.user_id == SYS_HMI_KEY_RESET);
#if PLUG_ENABLE_KEY_INPUT
                if (evt.source == SYS_EVT_SRC_KEY &&
                    evt.key.id == MID_KEY_ID_K3 &&
                    evt.key.event_type == MID_KEY_EVT_LONG) {
                    reset_req = true;
                }
#endif
                if (reset_req) {
                    Process_TryClearFault();
                }
            }
        } else {
            /* ---------------- [HSM 第 1 层: 正常运行域 SYS_CTRL_TOP_RUN] ---------------- */
            switch (s_ctrl_status.subStatus.mode) {
                case SYS_CTRL_RUN_IDLE:
                    if (has_evt) {
                        if (Process_IsStartRequest(&evt)) {
                            (void)APP_Process_Start();
#if PLUG_ENABLE_KEY_INPUT
                        } else if (evt.source == SYS_EVT_SRC_KEY &&
                                   evt.key.id == MID_KEY_ID_K6 &&
                                   evt.key.event_type == MID_KEY_EVT_LONG) {
                            Process_EnterRunMode(SYS_CTRL_RUN_SETTING);
#endif
                        } else if (evt.source == SYS_EVT_SRC_HMI_BTN && evt.tjc_btn.is_press) {
                            if (evt.tjc_btn.user_id == SYS_HMI_KEY_SETTING) {
                                Process_EnterRunMode(SYS_CTRL_RUN_SETTING);
                            } else if (evt.tjc_btn.user_id == SYS_HMI_KEY_MANUAL) {
                                Process_EnterRunMode(SYS_CTRL_RUN_MANUAL);
                            }
                        }
                    }
                    break;

                case SYS_CTRL_RUN_SETTING:
                    if (has_evt) {
                        if (evt.source == SYS_EVT_SRC_HMI_BTN &&
                            evt.tjc_btn.is_press &&
                            evt.tjc_btn.user_id == SYS_HMI_KEY_PAGE_BACK) {
                            Process_EnterRunMode(SYS_CTRL_RUN_IDLE);
#if PLUG_ENABLE_KEY_INPUT
                        } else if (evt.source == SYS_EVT_SRC_KEY &&
                                   evt.key.id == MID_KEY_ID_K6 &&
                                   evt.key.event_type == MID_KEY_EVT_LONG) {
                            Process_EnterRunMode(SYS_CTRL_RUN_IDLE);
                        } else if (evt.source == SYS_EVT_SRC_KEY) {
                            /* 调参期间的 K1/K2/K6 短按转发给区域 B (dt_hmi) 菜单任务 */
                            evt.ch_id = SYS_CH_B;
                            (void)Sys_Router_Dispatch(&evt);
#endif
                        }
                    }
                    break;

                case SYS_CTRL_RUN_MANUAL:
                    if (has_evt && evt.source == SYS_EVT_SRC_HMI_BTN && evt.tjc_btn.is_press) {
                        switch (evt.tjc_btn.user_id) {
                            case SYS_HMI_KEY_MAN_OUT1: Process_ToggleManualOutput(0u); break;
                            case SYS_HMI_KEY_MAN_OUT2: Process_ToggleManualOutput(1u); break;
                            case SYS_HMI_KEY_MAN_OUT3: Process_ToggleManualOutput(2u); break;
                            case SYS_HMI_KEY_MAN_OUT4: Process_ToggleManualOutput(3u); break;
                            case SYS_HMI_KEY_PAGE_BACK:
                            case SYS_HMI_KEY_STOP:
                                Process_EnterRunMode(SYS_CTRL_RUN_IDLE);
                                break;
                            default:
                                break;
                        }
                    }
                    break;

                case SYS_CTRL_RUN_AUTO:
                    if (has_evt && Process_IsStopRequest(&evt)) {
                        Process_EnterRunMode(SYS_CTRL_RUN_IDLE);
                        break;
                    }

                    /* ------------ [HSM 第 3 层: 自动步序状态机示例] ------------ */
                    switch (s_proc_status.state) {
                        case PROCESS_ST_PREPARE:
                            if (s_step_ticks > 0u) {
                                s_step_ticks--;
                                s_proc_status.countdown_s = (uint16_t)((s_step_ticks + 999u) / 1000u);
                            } else {
                                s_proc_status.state                     = PROCESS_ST_RUNNING;
                                s_ctrl_status.subStatus.autoStatus.step = 2u;
                                s_step_ticks                            = 5000u;
                                snprintf(s_state_text, sizeof(s_state_text), "AUTO:RUNNING");
                            }
                            break;

                        case PROCESS_ST_RUNNING:
                            if (s_step_ticks > 0u) {
                                s_step_ticks--;
                                s_proc_status.countdown_s = (uint16_t)((s_step_ticks + 999u) / 1000u);
                            } else {
                                s_proc_status.state = PROCESS_ST_DONE;
                            }
                            break;

                        case PROCESS_ST_DONE:
                            APP_Process_Stop();
                            s_ctrl_status.subStatus.mode = SYS_CTRL_RUN_IDLE;
                            Process_PostDisplayPage(SYS_DISPLAY_MAIN, 0);
                            break;

                        default:
                            Process_EnterRunMode(SYS_CTRL_RUN_IDLE);
                            break;
                    }
                    break;

                default:
                    Process_EnterRunMode(SYS_CTRL_RUN_IDLE);
                    break;
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CFG_PROCESS_PERIOD_MS));
    }
}
