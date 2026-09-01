#ifndef __APP_MAIN_H
#define __APP_MAIN_H

#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

void APP_Init(void);

#if APP_CFG_ENABLE_DEBUG_PRINT
void Debug_Printf(const char *format, ...);
void Debug_SendData(const uint8_t *data, uint16_t len);
#else
#define Debug_Printf(...)           ((void)0)
#define Debug_SendData(data, len)   ((void)0)
#endif

#endif /* __APP_MAIN_H */
