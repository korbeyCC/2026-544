/**
 * @file    app_Menu.c
 * @brief   数码管 HMI (区域 B) 二维参数菜单交互实现 (消费 SYS_CH_B 通道)
 */

#include "app_cfg.h"

#if PLUG_ENABLE_DT_HMI

#include "app_Menu.h"
#include "app_Show.h"
#include "mid_TM1650.h"
#include "mid_Key.h"
#include "mid_router.h"
#include "app_Data.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

uint8_t  dim1               = 0; /* 0: 主监控层, 1: 参数设置层, 2: 只读调试层 */
uint8_t  dim2               = 0; /* 当前项索引 */
uint16_t adjust_hold_ticks  = 0; /* 调值防闪烁保持计时器 */

char     prompt_str[6]      = {0};
uint16_t prompt_ticks       = 0;
uint8_t  reset_factory_flag = 0; /* 恢复出厂设置标志 (设为 7 触发，防误触) */

void APP_Menu_SetPrompt(const char *str, uint16_t ticks_50ms)
{
    if (str != NULL) {
        snprintf(prompt_str, sizeof(prompt_str), "%s", str);
        prompt_ticks = ticks_50ms;
    }
}

static void APP_Menu_AdjustParam(bool is_inc)
{
    adjust_hold_ticks = 30; /* 调值后 1.5s 保持数值稳定不交替闪烁 */

    switch (dim2) {
        case 0: /* 恢复出厂设置 PIN 码保护 (设为 7) */
            if (is_inc) {
                if (reset_factory_flag < 9) reset_factory_flag++;
            } else {
                if (reset_factory_flag > 0) reset_factory_flag--;
            }
            break;

        case 1: /* param_1 */
            if (is_inc) {
                if (app_data.param_1 <= 4950) app_data.param_1 += 50;
            } else {
                if (app_data.param_1 >= 150) app_data.param_1 -= 50;
            }
            APP_Data_SetDirty();
            break;

        case 2: /* param_2 */
            if (is_inc) {
                if (app_data.param_2 <= 1950) app_data.param_2 += 50;
            } else {
                if (app_data.param_2 >= 150) app_data.param_2 -= 50;
            }
            APP_Data_SetDirty();
            break;

        case 3: /* param_3 (方向极性 0 或 1) */
            app_data.param_3 = (app_data.param_3 == 0) ? 1 : 0;
            APP_Data_SetDirty();
            break;

        case 4: /* param_4 */
            if (is_inc) {
                if (app_data.param_4 < 50) app_data.param_4++;
            } else {
                if (app_data.param_4 > 1) app_data.param_4--;
            }
            APP_Data_SetDirty();
            break;

        default:
            break;
    }
}

void APP_DT_HMI_Init(void)
{
    /* 1. 注册 B 域显示队列通道 (SYS_CH_B, 深度 8) */
    (void)Sys_Router_RegisterQueue(SYS_CH_B, 8);

    /* 2. 初始化 TM1650 数码管驱动芯片 */
    MID_TM1650_Init();

    /* 3. 自闭环创生数码管显示任务与二维菜单交互任务 */
    xTaskCreate(APP_ShowTask, "APP_Show", APP_CFG_STACK_SHOW, NULL, APP_CFG_PRIO_SHOW, NULL);
    xTaskCreate(APP_MenuTask, "APP_Menu", APP_CFG_STACK_MENU, NULL, APP_CFG_PRIO_MENU, NULL);
}

void APP_MenuTask(void *pvParameters)
{
    (void)pvParameters;
    Sys_Event_t evt;
    TickType_t  last_wake = xTaskGetTickCount();

    while (1) {
        /* 消费区域 B 队列中的切页指示与按键转发事件 */
        while (Sys_Router_Poll(SYS_CH_B, &evt)) {
            if (evt.source == SYS_EVT_SRC_DISP_PAGE) {
                Sys_Display_Top_t target_top = (Sys_Display_Top_t)evt.tjc_page.top_status;

                if (target_top == SYS_DISPLAY_FAULT) {
                    g_system_fault_code = evt.tjc_page.sub_page;
                    dim1                = 0;
                    dim2                = 0;
                    reset_factory_flag  = 0;
                } else if (target_top == SYS_DISPLAY_SETTING) {
                    g_system_fault_code = 0;
                    dim1                = 1;
                    dim2                = 0;
                    reset_factory_flag  = 0;
                    APP_Menu_SetPrompt("-P1-", 10);
                } else {
                    if (dim1 == 1 && dim2 == 0 && reset_factory_flag == 7) {
                        APP_Data_ResetDefault();
                        APP_Menu_SetPrompt("-Clr-", 20);
                    }
                    g_system_fault_code = 0;
                    dim1                = 0;
                    dim2                = 0;
                    reset_factory_flag  = 0;
                }
                continue;
            }

            if (evt.source == SYS_EVT_SRC_KEY && dim1 == 1) {
                MID_Key_ID       key_id = (MID_Key_ID)evt.key.id;
                MID_KeyEventType event  = (MID_KeyEventType)evt.key.event_type;

                /* K6 短按: 在设置层内切换项目 (dim2 切换) */
                if (key_id == MID_KEY_ID_K6 && event == MID_KEY_EVT_RELEASE) {
                    dim2 = (dim2 + 1) % 5; /* 0 ~ 4 项循环 */
                }
                /* K1 / K2: 加减调参 */
                else if (key_id == MID_KEY_ID_K1 &&
                         (event == MID_KEY_EVT_RELEASE || event == MID_KEY_EVT_LONG_REP)) {
                    APP_Menu_AdjustParam(true);
                } else if (key_id == MID_KEY_ID_K2 &&
                           (event == MID_KEY_EVT_RELEASE || event == MID_KEY_EVT_LONG_REP)) {
                    APP_Menu_AdjustParam(false);
                }
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CFG_MENU_PERIOD_MS));
    }
}

#endif /* PLUG_ENABLE_DT_HMI */
