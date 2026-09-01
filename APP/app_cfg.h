#ifndef __APP_CFG_H
#define __APP_CFG_H

#include "main.h"

/* =============================================================================
 * STM32F103 标准工程模板 - 全局应用配置中枢 (Application Configuration)
 * =============================================================================
 * 设计原则：
 * 1. 集中管理所有任务与功能模块的使能开关。
 * 2. 仅在任务创生入口 (app_main.c) 处通过本文件宏进行裁剪。
 * 3. 底层组件 (MID/BSP/算法) 零宏侵入，未使能的代码由编译器/链接器自动剥离。
 * ============================================================================= */

/* -----------------------------------------------------------------------------
 * 1. 核心任务使能开关 (1: 开启, 0: 关闭)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_ENABLE_SHOW_TASK        1  /* 数码管显示任务开关 */
#define APP_CFG_ENABLE_KEY_TASK         1  /* 板载按键扫描任务开关 */
#define APP_CFG_ENABLE_SIGNAL_TASK      1  /* 外接/遥控输入信号扫描任务开关 */
#define APP_CFG_ENABLE_DATA_SAVE_TASK   1  /* 参数持久化守护任务开关 */
#define APP_CFG_ENABLE_MENU_TASK        1  /* 二维参数菜单交互任务开关 */
#define APP_CFG_ENABLE_MODBUS_TASK      0  /* Modbus RTU 主站通讯任务开关 (默认关闭) */
#define APP_CFG_ENABLE_PID_CONTROL      0  /* PID 闭环控制算法组件使能 (默认关闭) */

/* -----------------------------------------------------------------------------
 * 2. 调试输出开关与硬件映射
 * ----------------------------------------------------------------------------- */
#define APP_CFG_ENABLE_DEBUG_PRINT      0  /* 串口调试打印总开关 (0: 自动退化为空宏, 0字节占用) */

#if APP_CFG_ENABLE_DEBUG_PRINT
extern UART_HandleTypeDef huart1;
#define APP_CFG_DEBUG_UART_HANDLE       huart1 /* 调试串口关联句柄 */
#endif

/* -----------------------------------------------------------------------------
 * 3. 任务堆栈深度配置 (单位: Word / 4 字节)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_STACK_SHOW              128
#define APP_CFG_STACK_KEY               128
#define APP_CFG_STACK_SIGNAL            128
#define APP_CFG_STACK_DATA              128
#define APP_CFG_STACK_MENU              256
#define APP_CFG_STACK_MODBUS            256

/* -----------------------------------------------------------------------------
 * 4. 任务优先级配置 (数字越大优先级越高)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_PRIO_SHOW               1  /* 最低优先级：界面刷新 */
#define APP_CFG_PRIO_DATA               2  /* 普通优先级：参数存储守护 */
#define APP_CFG_PRIO_MENU               2  /* 普通优先级：菜单交互 */
#define APP_CFG_PRIO_KEY                3  /* 较高优先级：按键扫描 */
#define APP_CFG_PRIO_SIGNAL             3  /* 较高优先级：信号采样 */
#define APP_CFG_PRIO_MODBUS             4  /* 高优先级：实时通信断帧与调度 */

/* -----------------------------------------------------------------------------
 * 5. 系统时间与调度周期参数配置
 * ----------------------------------------------------------------------------- */
#define APP_CFG_SHOW_PERIOD_MS          50   /* 数码管刷新周期 (ms) */
#define APP_CFG_KEY_SCAN_PERIOD_MS      20   /* 按键扫描周期 (ms) */
#define APP_CFG_SIGNAL_SCAN_PERIOD_MS   10   /* 外接信号扫描周期 (ms) */
#define APP_CFG_DATA_CHECK_PERIOD_MS    200  /* Flash脏标记轮询周期 (ms) */
#define APP_CFG_MENU_PERIOD_MS          20   /* 菜单事件处理周期 (ms) */

/* -----------------------------------------------------------------------------
 * 6. 参数存储与硬件安全配置
 * ----------------------------------------------------------------------------- */
#define APP_CFG_DATA_MAGIC_NUMBER       0x5A5A2026 /* Flash 数据头校验魔数 */
#define APP_CFG_DATA_STRUCT_VERSION     1          /* 数据结构体版本号 */
#define APP_CFG_ENABLE_PVD_PROTECT      1          /* 使能 STM32 硬件 PVD 掉电紧急存盘 (1: 开启, 0: 关闭) */

#endif /* __APP_CFG_H */
