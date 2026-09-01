#ifndef __APP_MENU_H
#define __APP_MENU_H

#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

extern uint8_t dim1;
extern uint8_t dim2;
extern uint16_t adjust_hold_ticks;
extern char prompt_str[6];
extern uint16_t prompt_ticks;
extern uint8_t reset_factory_flag;

void APP_Menu_SetPrompt(const char *str, uint16_t ticks_50ms);
void APP_MenuTask(void *pvParameters);

#endif /* __APP_MENU_H */
