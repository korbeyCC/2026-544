/**
 * @file    app_tjc.h
 * @brief   陶晶驰 (TJC) 串口屏业务表现层与区域 B (显示域 HSM) 头文件
 * @note    管理区域 B 显示正交状态机 (MAIN / SETTING / MANUAL / FAULT)
 *          以及设置页参数草稿的本地录入、校验与提交落盘。
 */

#ifndef __APP_TJC_H
#define __APP_TJC_H

#include "main.h"
#include "mid_router.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 正交区域 B: 界面显示状态机与设置字段定义
 * ============================================================================= */

typedef struct {
    uint8_t page;             /**< 设置页内部子分页码 1..n */
} Sys_Display_SubStatus_t;

typedef struct {
    Sys_Display_Top_t       topStatus;  /**< 屏端当前展示的顶层页面类型 */
    Sys_Display_SubStatus_t subStatus;  /**< 页面内部子页状态 */
} Sys_Display_Status_t;

/**
 * @brief 通用设置页业务字段枚举 (Field ID, 新项目按需扩展)
 */
typedef enum {
    SYS_SET_FIELD_PARAM_1 = 1, /**< 通用设定参数 1 (app_data.param_1) */
    SYS_SET_FIELD_PARAM_2,     /**< 通用设定参数 2 (app_data.param_2) */
    SYS_SET_FIELD_PARAM_3,     /**< 通用设定参数 3 (app_data.param_3) */
    SYS_SET_FIELD_PARAM_4,     /**< 通用设定参数 4 (app_data.param_4) */
    SYS_SET_FIELD_COUNT
} Sys_Setting_Field_t;

/* =============================================================================
 * 2. 业务表现层公开接口
 * ============================================================================= */

/**
 * @brief  自闭环初始化 TJC 业务表现层并注册 SYS_CH_B 通道
 */
void APP_TJC_Init(void);

/**
 * @brief  FreeRTOS TJC 界面通信、B 域 HSM 状态流转与增量刷新任务
 */
void APP_TJC_Task(void *pvParameters);

/**
 * @brief  获取区域 B 显示状态机只读状态
 */
const Sys_Display_Status_t *APP_TJC_GetDisplayStatus(void);

/* =============================================================================
 * 3. 驱动测试专用轻量接口
 * ============================================================================= */
void APP_TJC_SetTestText(const char *txt);
void APP_TJC_SetWidgetText(const char *widget, const char *txt);
void APP_TJC_SetWidgetVal(const char *widget, uint32_t val);

#ifdef __cplusplus
}
#endif

#endif /* __APP_TJC_H */
