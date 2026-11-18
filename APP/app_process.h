/**
 * @file    app_process.h
 * @brief   区域 A (控制域 3 层 HSM) 核心状态机模板头文件
 * @note    架构层次拓扑 (3 层 HSM)：
 *          1. 顶层域 (topStatus):
 *             - SYS_CTRL_TOP_FAULT : 故障锁定域 (全输出切断，仅响应人工消警复位)
 *             - SYS_CTRL_TOP_RUN   : 正常运行主域
 *          2. 运行子模式层 (subStatus.mode):
 *             - SYS_CTRL_RUN_IDLE    : 待机就绪模式
 *             - SYS_CTRL_RUN_SETTING : 参数设置模式 (闭锁自动启动)
 *             - SYS_CTRL_RUN_MANUAL  : 手动调试模式 (输出单步点动)
 *             - SYS_CTRL_RUN_AUTO    : 自动运行模式
 *          3. 自动工艺步序层 (Process_State_t):
 *             - PROCESS_ST_IDLE -> PROCESS_ST_PREPARE -> PROCESS_ST_RUNNING -> PROCESS_ST_DONE
 */

#ifndef __APP_PROCESS_H
#define __APP_PROCESS_H

#include "app_cfg.h"
#include "mid_router.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 区域 A (控制域 HSM) 顶层域与运行子模式状态定义
 * ============================================================================= */

/**
 * @brief 区域 A 顶层运行主域枚举 (HSM Layer 1)
 */
typedef enum {
    SYS_CTRL_TOP_RUN = 0,     /**< 正常运行主域 (下方可流转待机、设置、手动或自动工序) */
    SYS_CTRL_TOP_FAULT        /**< 故障锁定域 (全输出紧急切断，闭锁自动工序，需人工消警) */
} Sys_Ctrl_Top_t;

/**
 * @brief 区域 A RUN 域下的操作模式子状态 (HSM Layer 2)
 */
typedef enum {
    SYS_CTRL_RUN_IDLE = 0,    /**< 待机就绪模式 */
    SYS_CTRL_RUN_SETTING,     /**< 参数设置模式 (允许 B 域调参，闭锁工序启动) */
    SYS_CTRL_RUN_MANUAL,      /**< 手动调试模式 (允许人工点动控制各路输出) */
    SYS_CTRL_RUN_AUTO         /**< 自动运行模式 (第 3 层工艺步序状态机执行中) */
} Sys_Ctrl_Run_Sub_t;

typedef struct {
    uint8_t step;             /**< 自动工序当前步序号 1..n; 0 表示待机 */
} Sys_Ctrl_Auto_Status_t;

typedef struct {
    Sys_Ctrl_Run_Sub_t     mode;        /**< 当前所处的运行子模式 */
    Sys_Ctrl_Auto_Status_t autoStatus;  /**< 自动模式下的细分步骤 */
} Sys_Ctrl_SubStatus_t;

typedef struct {
    Sys_Ctrl_Top_t       topStatus;     /**< 顶层域: RUN 或 FAULT */
    Sys_Ctrl_SubStatus_t subStatus;     /**< 子状态: mode 与 step */
} Sys_Control_Status_t;

/* =============================================================================
 * 2. 自动工艺流程子状态枚举与遥测结构体 (HSM Layer 3 - 按具体项目扩展)
 * ============================================================================= */
typedef enum {
    PROCESS_ST_IDLE = 0,      /**< 空闲待机 */
    PROCESS_ST_PREPARE,       /**< 准备/预热阶段 (示例) */
    PROCESS_ST_RUNNING,       /**< 主执行阶段 (示例) */
    PROCESS_ST_DONE           /**< 流程圆满完成 */
} Process_State_t;

typedef struct {
    Process_State_t state;        /**< 当前自动流程子状态 */
    uint16_t        countdown_s;  /**< 倒计时剩余秒数 (示例遥测) */
    bool            is_running;   /**< 当前是否正处于自动运行流程中 */
} Process_Status_t;

/* =============================================================================
 * 3. 区域 A 导出 API
 * ============================================================================= */

/**
 * @brief  初始化区域 A 控制状态机、注册 SYS_CH_A/C 通道并创生 1ms 调度任务
 */
void APP_Process_Init(void);

/**
 * @brief  触发启动自动流程
 */
bool APP_Process_Start(void);

/**
 * @brief  停止或中止当前正在执行的自动流程
 */
void APP_Process_Stop(void);

/**
 * @brief  获取当前自动流程运行状态只读指针
 */
const Process_Status_t *APP_Process_GetStatus(void);

/**
 * @brief  获取区域 A 顶层与子模式控制状态只读指针
 */
const Sys_Control_Status_t *APP_Process_GetCtrlStatus(void);

/**
 * @brief  获取当前最高优先级锁存故障码
 */
Sys_Fault_Code_t APP_Process_GetAlarmCode(void);

/**
 * @brief  读取手动模式下指定输出通道的期望状态
 */
bool APP_Process_GetManualOutput(uint8_t out_channel);

/**
 * @brief  获取当前状态的可读文本描述 (供 HMI 显示与调试使用)
 */
const char *APP_Process_GetStateText(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_PROCESS_H */
