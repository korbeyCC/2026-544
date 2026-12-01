/**
 * @file    app_process.h
 * @brief   2026-544 主业务控制与灯光调度任务接口
 */

#ifndef __APP_PROCESS_H
#define __APP_PROCESS_H

#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  初始化主业务控制模块并创建核心调度任务
 * @param  无
 * @retval 无
 */
void APP_Process_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_PROCESS_H */
