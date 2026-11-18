/**
 * @file    app_Menu.h
 * @brief   数码管 HMI (区域 B) 二维参数菜单与显示调度入口头文件
 */

#ifndef __APP_MENU_H
#define __APP_MENU_H

#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

extern uint8_t  dim1;
extern uint8_t  dim2;
extern uint16_t adjust_hold_ticks;
extern char     prompt_str[6];
extern uint16_t prompt_ticks;
extern uint8_t  reset_factory_flag;

/**
 * @brief  自闭环初始化数码管 HMI 插件 (TM1650 + 注册 SYS_CH_B + 创生显示/菜单任务)
 */
void APP_DT_HMI_Init(void);

void APP_Menu_SetPrompt(const char *str, uint16_t ticks_50ms);
void APP_MenuTask(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* __APP_MENU_H */
