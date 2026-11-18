/**
 * @file    app_show.c
 * @brief   数码管 HMI (区域 B) 显示渲染任务实现
 */

#include "app_cfg.h"

#if PLUG_ENABLE_DT_HMI

#include "app_Show.h"
#include "app_main.h"
#include "app_Data.h"
#include "app_Menu.h"
#include "mid_SEG.h"
#include "mid_TM1650.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

uint8_t g_system_fault_code = 0;

void APP_ShowTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();

    uint8_t SEG_W[4]         = {19, 19, 19, 19}; /* 字模索引缓冲区 */
    uint8_t SEG_Flag[4]      = {0, 0, 0, 0};     /* 小数点 DP 缓冲区 */
    uint8_t SEG_Show_Data[4] = {0};              /* 物理输出段码 */

    uint16_t flicker_cnt = 0;

    while (1) {
        /* 上电稳定延时期间显示待机横杠，避免外设未就绪前误显数据 */
        if (!APP_Startup_IsReady()) {
            uint8_t dash_idx = CharToSegIndex('-');
            SEG_W[0] = SEG_W[1] = SEG_W[2] = SEG_W[3] = dash_idx;
            SEG_Flag[0] = SEG_Flag[1] = SEG_Flag[2] = SEG_Flag[3] = 0;
            MID_SEG_Display(SEG_W, SEG_Flag, 4, SEG_Show_Data);
            MID_TM1650_DisplayWrite(SEG_Show_Data, 4);
            vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(APP_CFG_SHOW_PERIOD_MS));
            continue;
        }

        if (adjust_hold_ticks > 0) {
            adjust_hold_ticks--;
        }

        if (prompt_ticks > 0) {
            prompt_ticks--;
        }

        flicker_cnt++;
        if (flicker_cnt >= 20) {
            flicker_cnt = 0; /* 20 * 50ms = 1000ms 交替周期 */
        }

        /* ----------------------------------------------------
         * 优先级 1: 故障急停报警显示 (ErrX)
         * ---------------------------------------------------- */
        if (g_system_fault_code > 0) {
            SEG_Flag[0] = SEG_Flag[1] = SEG_Flag[2] = SEG_Flag[3] = 0;
            SEG_W[0] = CharToSegIndex('E');
            SEG_W[1] = CharToSegIndex('r');
            SEG_W[2] = CharToSegIndex('r');
            SEG_W[3] = (g_system_fault_code <= 9) ? g_system_fault_code : CharToSegIndex('-');
        }
        /* ----------------------------------------------------
         * 优先级 2: 文本提示短闪动画 (如 -P1-, -Clr-)
         * ---------------------------------------------------- */
        else if (prompt_ticks > 0) {
            SEG_Flag[0] = SEG_Flag[1] = SEG_Flag[2] = SEG_Flag[3] = 0;
            size_t len = strlen(prompt_str);
            for (int i = 0; i < 4; i++) {
                SEG_W[i] = ((size_t)i < len) ? CharToSegIndex(prompt_str[i]) : 19;
            }
        }
        /* ----------------------------------------------------
         * 优先级 3: 参数设置层 (dim1 == 1)
         * ---------------------------------------------------- */
        else if (dim1 == 1) {
            SEG_Flag[0] = SEG_Flag[1] = SEG_Flag[2] = SEG_Flag[3] = 0;

            /* 前 500ms (未调值时) 交替显示项目编号 -qX- */
            if (adjust_hold_ticks == 0 && flicker_cnt < 10) {
                SEG_W[0] = CharToSegIndex('-');
                SEG_W[1] = CharToSegIndex('q');
                SEG_W[2] = (dim2 <= 9) ? dim2 : 19;
                SEG_W[3] = CharToSegIndex('-');
            }
            /* 后 500ms (或调值期间) 稳定显示当前项参数值 */
            else {
                uint32_t param_val = 0;
                switch (dim2) {
                    case 0:  param_val = reset_factory_flag; break;
                    case 1:  param_val = app_data.param_1;   break;
                    case 2:  param_val = app_data.param_2;   break;
                    case 3:  param_val = app_data.param_3;   break;
                    case 4:  param_val = app_data.param_4;   break;
                    default: param_val = 0;                  break;
                }

                if (param_val > 9999) param_val = 9999;
                SEG_W[0] = (uint8_t)((param_val / 1000) % 10);
                SEG_W[1] = (uint8_t)((param_val / 100) % 10);
                SEG_W[2] = (uint8_t)((param_val / 10) % 10);
                SEG_W[3] = (uint8_t)(param_val % 10);
            }
        }
        /* ----------------------------------------------------
         * 优先级 4: 主界面 & 实时监测层 (dim1 == 0)
         * ---------------------------------------------------- */
        else {
            uint32_t val = app_data.param_1;
            if (val > 9999) val = 9999;

            SEG_Flag[0] = SEG_Flag[1] = SEG_Flag[2] = SEG_Flag[3] = 0;
            SEG_W[0] = (uint8_t)((val / 1000) % 10);
            SEG_W[1] = (uint8_t)((val / 100) % 10);
            SEG_W[2] = (uint8_t)((val / 10) % 10);
            SEG_W[3] = (uint8_t)(val % 10);
        }

        /* 转换为段码并下发至 TM1650 显存 */
        MID_SEG_Display(SEG_W, SEG_Flag, 4, SEG_Show_Data);
        MID_TM1650_DisplayWrite(SEG_Show_Data, 4);

        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(APP_CFG_SHOW_PERIOD_MS));
    }
}

#endif /* PLUG_ENABLE_DT_HMI */
