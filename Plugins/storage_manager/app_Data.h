#ifndef __APP_DATA_H
#define __APP_DATA_H

#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * @brief  系统掉电持久化参数结构体 (32位对齐)
 */
typedef struct {
    uint32_t magic_number;     /* 校验魔数 (默认 APP_CFG_DATA_MAGIC_NUMBER) */
    uint16_t struct_version;   /* 数据结构版本 (默认 APP_CFG_DATA_STRUCT_VERSION) */
    uint16_t param_1;          /* 通用参数 1 (如行程上限/目标高度) */
    uint16_t param_2;          /* 通用参数 2 (如运行速度) */
    uint16_t param_3;          /* 通用参数 3 (如极性方向) */
    uint16_t param_4;          /* 通用参数 4 (如保护差值) */
    uint16_t param_5;          /* 通用参数 5 (如过流门限) */
    uint16_t param_6;          /* 通用参数 6 (如延时时间) */
    uint16_t param_7;          /* 通用参数 7 (如微调步进) */
    uint16_t param_8;          /* 通用参数 8 (如反弹距离) */
    uint16_t reserved[6];      /* 预留字节，保证结构体对齐 */
} APP_DATA_HandleTypeDef;

extern APP_DATA_HandleTypeDef app_data;
extern volatile uint8_t EEPROMSet;
extern volatile bool g_sys_ready;

void APP_Data_Init(void);
void APP_Data_Storage(void);
void APP_Data_ResetDefault(void);
void APP_Data_Task(void *pvParameters);

#endif /* __APP_DATA_H */
