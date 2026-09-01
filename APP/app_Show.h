#ifndef __APP_SHOW_H
#define __APP_SHOW_H

#include "app_cfg.h"
#include <stdint.h>

extern uint8_t g_system_fault_code; /* 0: 正常, 1~9: 对应 Err1~Err9 报警 */

void APP_ShowTask(void *pvParameters);

#endif /* __APP_SHOW_H */
