#ifndef __APP_CFG_H
#define __APP_CFG_H

#include "main.h"

/* =============================================================================
 * 2026-544 智能压感幻彩灯球 - 全局应用配置中枢 (Application Configuration)
 * =============================================================================
 * 设计原则：
 * 1. 仅保留本项目所需的持久化存储插件，其余模板垂直插件统一裁剪关闭。
 * 2. 集中管理任务堆栈、优先级、周期节拍与系统安全参数。
 * ============================================================================= */

/* -----------------------------------------------------------------------------
 * 1. 模板垂直插件使能裁决 (1: 启用, 0: 裁剪关闭)
 * ----------------------------------------------------------------------------- */
#define PLUG_ENABLE_STORAGE             1  /* 参数持久化存储插件 (末页 0x0800FC00 存 NFC UID 与校准参数) */
#define PLUG_ENABLE_LED_RELAY           0  /* 裁剪关闭：无普通 IO 继电器/指示灯插件需求 */
#define PLUG_ENABLE_MOTOR_CTRL          0  /* 裁剪关闭：无电机控制 */
#define PLUG_ENABLE_KEY_INPUT           0  /* 裁剪关闭：无物理按键面板 */
#define PLUG_ENABLE_SIGNAL_INPUT        0  /* 裁剪关闭：压感采样式专用模块 app_fsr 独立实现 */
#define PLUG_ENABLE_DT_HMI              0  /* 裁剪关闭：无 TM1650 数码管 */
#define PLUG_ENABLE_TJC_HMI             0  /* 裁剪关闭：无陶晶驰串口屏 */
#define PLUG_ENABLE_MODBUS              0  /* 裁剪关闭：无 Modbus 主站 */
#define PLUG_ENABLE_MODBUS_SLAVE        0  /* 裁剪关闭：无 Modbus 从站 */
#define PLUG_ENABLE_PID                 0  /* 裁剪关闭：无 PID 闭环 */

/* -----------------------------------------------------------------------------
 * 2. 调试输出开关与硬件映射
 * ----------------------------------------------------------------------------- */
#define APP_CFG_ENABLE_DEBUG_PRINT      0  /* 串口调试打印总开关 (USART1 已分配给蓝牙透传，默认关闭) */

#if APP_CFG_ENABLE_DEBUG_PRINT
extern UART_HandleTypeDef huart1;
#define APP_CFG_DEBUG_UART_HANDLE       huart1 /* 调试串口句柄 */
#endif

/* -----------------------------------------------------------------------------
 * 3. FreeRTOS 任务堆栈深度配置 (单位: Word = 4 字节)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_STACK_DATA              160u /* 参数存储后台守护任务 (640B) */
#define APP_CFG_STACK_PROCESS           256u /* 核心灯光/主业务任务 (1024B) */
#define APP_CFG_STACK_FSR               192u /* 10 路压感分时采样任务 (768B) */
#define APP_CFG_STACK_BLE               256u /* 蓝牙透传协议解析任务 (1024B) */
#define APP_CFG_STACK_SYSMON            128u /* 系统监控与喂狗任务 (512B) */

/* -----------------------------------------------------------------------------
 * 4. FreeRTOS 任务优先级配置 (数字越大优先级越高)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_PRIO_SYSMON             1u /* 低优先级：看门狗与电源监控 */
#define APP_CFG_PRIO_DATA               2u /* 普通优先级：Flash 参数落盘守护 */
#define APP_CFG_PRIO_PROCESS            3u /* 较高优先级：50Hz 灯光渲染与交互状态机 */
#define APP_CFG_PRIO_FSR                3u /* 较高优先级：5ms 压感通道切换与 ADC 采集 */
#define APP_CFG_PRIO_BLE                4u /* 高优先级：蓝牙串口帧解析与实时响应 */

/* -----------------------------------------------------------------------------
 * 5. 系统上电稳定延时与周期节拍配置
 * ----------------------------------------------------------------------------- */
#define APP_CFG_STARTUP_DELAY_MS        100u /* 上电外设稳定延时 (ms) */
#define APP_CFG_DATA_CHECK_PERIOD_MS    200u /* Flash 脏标记轮询周期 (ms) */
#define APP_CFG_PROCESS_PERIOD_MS       20u  /* 主渲染/业务周期 (20ms = 50Hz) */
#define APP_CFG_FSR_SCAN_PERIOD_MS      5u   /* 压感单通道切换稳态节拍 (5ms/路) */

/* -----------------------------------------------------------------------------
 * 6. 参数存储与硬件安全配置 (storage_manager)
 *    注：本项目无需掉电高频计数；关闭 PVD 中断写 Flash 以杜绝欠压擦页破坏参数区
 * ----------------------------------------------------------------------------- */
#define APP_CFG_DATA_MAGIC_NUMBER       0x54420261u /* 2026-544 专属 Flash 校验魔数 */
#define APP_CFG_DATA_STRUCT_VERSION     1u          /* 参数结构体版本号 */
#define APP_CFG_ENABLE_PVD_PROTECT      0           /* 关闭 PVD 掉电写盘，避免欠压擦除末页 */
#define APP_CFG_ENABLE_PVD_COUNT_LOG    0           /* 关闭倒数第 2 页免擦除计数日志 */

#endif /* __APP_CFG_H */
