#ifndef __APP_MAIN_H
#define __APP_MAIN_H

#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  应用层总初始化与垂直插件三层自举入口 (在 RTOS 调度环境中执行)
 */
void APP_Init(void);

/**
 * @brief  查询上电稳定延时是否结束
 * @retval true-已稳定就绪，控制域与显示刷新可正常运行; false-仍在上电待机期
 */
bool APP_Startup_IsReady(void);

#if APP_CFG_ENABLE_DEBUG_PRINT
void Debug_Printf(const char *format, ...);
void Debug_SendData(const uint8_t *data, uint16_t len);
#else
#define Debug_Printf(...)           ((void)0)
#define Debug_SendData(data, len)   ((void)0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* __APP_MAIN_H */
