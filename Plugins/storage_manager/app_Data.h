/**
 * @file    app_Data.h
 * @brief   系统参数持久化存储插件头文件 (单一数据源 + PVD 掉电双保险存盘)
 */

#ifndef __APP_DATA_H
#define __APP_DATA_H

#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  系统掉电持久化参数结构体 (32位对齐, 新项目按需扩展字段并递增版本号)
 */
typedef struct {
    uint32_t magic_number;     /**< 校验魔数 (默认 APP_CFG_DATA_MAGIC_NUMBER) */
    uint16_t struct_version;   /**< 数据结构版本 (默认 APP_CFG_DATA_STRUCT_VERSION) */
    uint16_t param_1;          /**< 通用参数 1 (如行程上限/目标值) */
    uint16_t param_2;          /**< 通用参数 2 (如运行速度/时间) */
    uint16_t param_3;          /**< 通用参数 3 (如极性方向/模式) */
    uint16_t param_4;          /**< 通用参数 4 (如保护差值/回差) */
    uint16_t param_5;          /**< 通用参数 5 */
    uint16_t param_6;          /**< 通用参数 6 */
    uint16_t param_7;          /**< 通用参数 7 */
    uint16_t param_8;          /**< 通用参数 8 */
    uint16_t reserved[6];      /**< 预留字节，保证结构体字对齐 */
} APP_DATA_HandleTypeDef;

extern APP_DATA_HandleTypeDef app_data;
extern volatile uint8_t       EEPROMSet;
extern volatile bool          g_sys_ready;

/**
 * @brief  初始化存储管理插件 (Flash 装载 + 校验 + 自闭环创生守护任务)
 */
void APP_Data_Init(void);

/**
 * @brief  立即同步将参数写入 Flash (关中断保护)
 */
void APP_Data_Storage(void);

/**
 * @brief  恢复出厂默认参数并立即落盘
 */
void APP_Data_ResetDefault(void);

/**
 * @brief  参数持久化后台守护任务 (脏标记轮询写入)
 */
void APP_Data_Task(void *pvParameters);

/**
 * @brief  标记参数数据为脏状态，通知后台守护任务按周期落盘
 */
#define APP_Data_SetDirty() do { EEPROMSet = 1u; } while (0)

#ifdef __cplusplus
}
#endif

#endif /* __APP_DATA_H */
