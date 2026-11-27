#ifndef __APP_CFG_H
#define __APP_CFG_H

#include "main.h"

/* =============================================================================
 * STM32F103 标准工程模板 - 全局应用配置中枢 (Application Configuration)
 * =============================================================================
 * 设计原则：
 * 1. 集中管理所有垂直插件与核心控制任务的使能开关。
 * 2. 插件间通过 event_router (SYS_CH_A/B/C) 解耦通信，底层驱动(MID/BSP)零宏侵入。
 * 3. APP_Init() 按"底座基础设施 -> 插件自闭环自举 -> 区域A业务状态机"三层启动。
 * ============================================================================= */

/* -----------------------------------------------------------------------------
 * 1. 垂直插件模块使能裁决中枢 (1: 启用插件, 0: 裁剪关闭)
 *    注: PLUG_ENABLE_DT_HMI 与 PLUG_ENABLE_TJC_HMI 均作为区域 B 显示插件注册 SYS_CH_B，
 *        常规工程按实际屏幕硬件二选一开启。
 * ----------------------------------------------------------------------------- */
#define PLUG_ENABLE_STORAGE             1  /* 参数持久化存储插件 (末页配置 + 倒数第2页 PVD 免擦除计数日志) */
#define PLUG_ENABLE_LED_RELAY           1  /* 通用开关量/指示灯/继电器/非阻塞闪烁与有源蜂鸣节奏插件 */
#define PLUG_ENABLE_MOTOR_CTRL          0  /* 无刷/直流电机档位调速与防带速换向安全控制插件 (按需开启) */
#define PLUG_ENABLE_KEY_INPUT           1  /* 面板物理/矩阵按键扫描插件 */
#define PLUG_ENABLE_SIGNAL_INPUT        1  /* 外部开关量、安全联锁、ADC 滤波与 FG 脉宽工况插件 */
#define PLUG_ENABLE_DT_HMI              1  /* 数码管显示与二维参数菜单插件 (TM1650) */
#define PLUG_ENABLE_TJC_HMI             0  /* 陶晶驰串口屏 MVP 交互插件 (USART1) */
#define PLUG_ENABLE_MODBUS              0  /* Modbus RTU 主站通讯插件 (默认关闭) */
#define PLUG_ENABLE_MODBUS_SLAVE        0  /* Modbus RTU 从站通讯插件 (默认关闭，可与主站共用不同串口) */
#define PLUG_ENABLE_PID                 0  /* PID 闭环控制算法组件使能 (默认关闭) */

/* -----------------------------------------------------------------------------
 * 2. 调试输出开关与硬件映射
 * ----------------------------------------------------------------------------- */
#define APP_CFG_ENABLE_DEBUG_PRINT      0  /* 串口调试打印总开关 (0: 退化为空宏, 0字节占用) */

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
#define APP_CFG_STACK_MENU              192
#define APP_CFG_STACK_TJC               256
#define APP_CFG_STACK_PROCESS           256
#define APP_CFG_STACK_MODBUS            256

/* -----------------------------------------------------------------------------
 * 4. 任务优先级配置 (数字越大优先级越高)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_PRIO_SHOW               1  /* 低优先级：数码管刷新 */
#define APP_CFG_PRIO_DATA               2  /* 普通优先级：参数存储守护 */
#define APP_CFG_PRIO_MENU               2  /* 普通优先级：数码管菜单/显示B域 */
#define APP_CFG_PRIO_TJC                2  /* 普通优先级：串口屏交互/显示B域 */
#define APP_CFG_PRIO_KEY                3  /* 较高优先级：按键扫描 */
#define APP_CFG_PRIO_SIGNAL             3  /* 较高优先级：信号采样与安全检测 */
#define APP_CFG_PRIO_PROCESS            3  /* 较高优先级：区域A核心控制HSM */
#define APP_CFG_PRIO_MODBUS             4  /* 高优先级：实时通信断帧与调度 */

/* -----------------------------------------------------------------------------
 * 5. 系统上电稳定延时与调度周期参数配置
 * ----------------------------------------------------------------------------- */
#define APP_CFG_STARTUP_DELAY_MS        1000u /* 上电外设/传感器稳定延时 (ms) */
#define APP_CFG_SHOW_PERIOD_MS          50u   /* 数码管刷新周期 (ms) */
#define APP_CFG_MENU_PERIOD_MS          20u   /* 数码管菜单消费周期 (ms) */
#define APP_CFG_TJC_PERIOD_MS           50u   /* 串口屏收发与刷新周期 (ms) */
#define APP_CFG_DATA_CHECK_PERIOD_MS    200u  /* Flash脏标记轮询周期 (ms) */
#define APP_CFG_PROCESS_PERIOD_MS       1u    /* 区域A控制域状态机节拍 (ms) */

/* -----------------------------------------------------------------------------
 * 6. 参数存储与硬件安全配置
 * ----------------------------------------------------------------------------- */
#define APP_CFG_DATA_MAGIC_NUMBER       0x5A5A2026u /* Flash 数据头校验魔数 */
#define APP_CFG_DATA_STRUCT_VERSION     2u          /* 数据结构体版本号 (V2: 新增 CRC16 校验与双页隔离) */
#define APP_CFG_ENABLE_PVD_PROTECT      1           /* 使能硬件 PVD 2.9V 掉电紧急存盘 (含完整 NVIC/EXTI16) */
#define APP_CFG_ENABLE_PVD_COUNT_LOG    1           /* 开启倒数第 2 页 8B 免擦除追加日志 (掉电 0.25ms 不碰参数页) */

#endif /* __APP_CFG_H */
