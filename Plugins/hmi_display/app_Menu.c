#include "app_Menu.h"
#include "mid_Key.h"
#include "app_Data.h"
#include <stdio.h>
#include <string.h>

uint8_t dim1               = 0; /* 0: 主监控层, 1: 参数设置层, 2: 只读调试层 */
uint8_t dim2               = 0; /* 当前项索引 */
uint16_t adjust_hold_ticks = 0; /* 调值防闪烁保持计时器 */

char prompt_str[6]    = {0};
uint16_t prompt_ticks = 0;
uint8_t reset_factory_flag = 0; /* 恢复出厂设置标志 (设为 7 触发，防误触) */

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
            EEPROMSet = 1;
            break;

        case 2: /* param_2 */
            if (is_inc) {
                if (app_data.param_2 <= 1950) app_data.param_2 += 50;
            } else {
                if (app_data.param_2 >= 150) app_data.param_2 -= 50;
            }
            EEPROMSet = 1;
            break;

        case 3: /* param_3 (方向极性 0 或 1) */
            app_data.param_3 = (app_data.param_3 == 0) ? 1 : 0;
            EEPROMSet = 1;
            break;

        case 4: /* param_4 */
            if (is_inc) {
                if (app_data.param_4 < 50) app_data.param_4++;
            } else {
                if (app_data.param_4 > 1) app_data.param_4--;
            }
            EEPROMSet = 1;
            break;

        default: break;
    }
}

void APP_MenuTask(void *pvParameters)
{
    (void)pvParameters;
    MID_KEY_SingleKeyMsg key_msg;

    while (1) {
        if (MID_Key_GetSingleEvent(&key_msg, pdMS_TO_TICKS(APP_CFG_MENU_PERIOD_MS))) {
            /* 1. K6 长按：切换进入/退出设置菜单 (dim1: 0 <-> 1) */
            if (key_msg.key_id == MID_KEY_ID_K6 && key_msg.event == MID_KEY_EVT_LONG) {
                if (dim1 == 0) {
                    dim1 = 1;
                    dim2 = 0;
                    reset_factory_flag = 0;
                    APP_Menu_SetPrompt("-P1-", 10);
                } else {
                    if (dim1 == 1 && dim2 == 0 && reset_factory_flag == 7) {
                        APP_Data_ResetDefault();
                        APP_Menu_SetPrompt("-Clr-", 20);
                    }
                    dim1 = 0;
                    dim2 = 0;
                    reset_factory_flag = 0;
                }
            }
            /* 2. K6 短按：在设置层内切换项目 (dim2 切换) */
            else if (key_msg.key_id == MID_KEY_ID_K6 && key_msg.event == MID_KEY_EVT_RELEASE) {
                if (dim1 == 1) {
                    dim2 = (dim2 + 1) % 5; /* 0 ~ 4 项循环 */
                }
            }
            /* 3. K1 / K2 加减调参 */
            else if (dim1 == 1) {
                if (key_msg.key_id == MID_KEY_ID_K1 &&
                    (key_msg.event == MID_KEY_EVT_RELEASE || key_msg.event == MID_KEY_EVT_LONG_REP)) {
                    APP_Menu_AdjustParam(true);
                } else if (key_msg.key_id == MID_KEY_ID_K2 &&
                           (key_msg.event == MID_KEY_EVT_RELEASE || key_msg.event == MID_KEY_EVT_LONG_REP)) {
                    APP_Menu_AdjustParam(false);
                }
            }
        }
    }
}
