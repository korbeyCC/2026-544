#ifndef __APP_CFG_H
#define __APP_CFG_H

#include "main.h"

/* =============================================================================
 * 2026-544 智能压感幻彩灯球 - 全局应用配置中枢 (Application Configuration)
 * =============================================================================
 * 工程目录分层约定：
 * - Utils/   : 纯软件通用工具箱 (ring_buffer, crc16，零硬件依赖，全层可调用)
 * - Plugins/ : 可跨项目复用的垂直硬件/功能插件 (storage_manager, ws2812_dma, ble_hf500)
 * - BSP/     : 2026-544 本板专属硬件驱动 (bsp_main, bsp_GPIO, bsp_fsr_adc)
 * - APP/     : 2026-544 专属核心业务与协议 (app_main, app_fsr, app_ble_proto, app_process)
 * ============================================================================= */

/* -----------------------------------------------------------------------------
 * 1. 垂直功能插件使能开关 (1: 启用, 0: 关闭)
 * ----------------------------------------------------------------------------- */
#define PLUG_ENABLE_STORAGE   1 /* Flash 末页参数持久化插件 (Plugins/storage_manager) */
#define PLUG_ENABLE_WS2812    1 /* WS2812B 8珠乒乓 DMA 插件 (Plugins/ws2812_dma) */
#define PLUG_ENABLE_BLE_HF500 1 /* 汉枫 HF-BL500 双 DMA 蓝牙插件 (Plugins/ble_hf500) */

/* -----------------------------------------------------------------------------
 * 2. 调试观测与硬件测试总开关 (开发期设 1 方便 Keil Watch/硬件测试，量产期置 0 释放 RAM)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_ENABLE_DEBUG_WATCH 1 /* 总开关：控制 g_fsr_debug / g_ble_debug / 蓝牙回显 / 灯带测试 */
#define APP_CFG_ENABLE_DEBUG_PRINT 0 /* 串口调试打印开关 (USART1 已分配给蓝牙，默认关闭) */

#if APP_CFG_ENABLE_DEBUG_WATCH
    #define APP_CFG_TEST_LED_MODE 0u /* 灯带测试模式: 0=正常球面引擎业务, 1=流水灯, 2=单灯波形 */
#else
    #define APP_CFG_TEST_LED_MODE 0u /* 发布态强制关闭硬件测试模式 */
#endif

#if APP_CFG_ENABLE_DEBUG_PRINT
extern UART_HandleTypeDef huart1;
    #define APP_CFG_DEBUG_UART_HANDLE huart1 /* 调试串口句柄 */
#endif

/* -----------------------------------------------------------------------------
 * 3. FreeRTOS 任务堆栈深度配置 (单位: Word = 4 字节)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_STACK_DATA    160u /* 参数存储后台守护任务 (640B) */
#define APP_CFG_STACK_PROCESS 256u /* 核心灯光/主业务任务 (1024B) */
#define APP_CFG_STACK_FSR     192u /* 10 路压感分时采样任务 (768B) */
#define APP_CFG_STACK_BLE     256u /* 蓝牙透传协议解析任务 (1024B) */
#define APP_CFG_STACK_SYSMON  128u /* 系统监控与喂狗任务 (512B) */

/* -----------------------------------------------------------------------------
 * 4. FreeRTOS 任务优先级配置 (数字越大优先级越高)
 * ----------------------------------------------------------------------------- */
#define APP_CFG_PRIO_SYSMON  1u /* 低优先级：看门狗与电源监控 */
#define APP_CFG_PRIO_DATA    2u /* 普通优先级：Flash 参数落盘守护 */
#define APP_CFG_PRIO_PROCESS 3u /* 较高优先级：50Hz 灯光渲染与交互状态机 */
#define APP_CFG_PRIO_FSR     3u /* 较高优先级：5ms 压感通道切换与 ADC 采集 */
#define APP_CFG_PRIO_BLE     4u /* 高优先级：蓝牙串口帧解析与实时响应 */

/* -----------------------------------------------------------------------------
 * 5. 系统上电稳定延时与周期节拍配置
 * ----------------------------------------------------------------------------- */
#define APP_CFG_STARTUP_DELAY_MS     100u /* 上电外设稳定延时 (ms) */
#define APP_CFG_DATA_CHECK_PERIOD_MS 200u /* Flash 脏标记轮询周期 (ms) */
#define APP_CFG_PROCESS_PERIOD_MS    10u  /* 主渲染/业务周期 (10ms = 100Hz) */
#define APP_CFG_FSR_SCAN_PERIOD_MS   5u   /* 压感单通道切换稳态节拍 (5ms/路) */
#define APP_CFG_BATT_POLL_PERIOD_MS  500u /* 电源芯片 (SW6106/SW6201S) 电池状态轮询周期 (ms) */
#define APP_CFG_PMIC_MODEL           0u   /* 电源芯片兼容模式: 0=上电自动识别, 1=强制 SW6106, 2=强制 SW6201S */

/* -----------------------------------------------------------------------------
 * 6. 参数存储与硬件安全配置 (storage_manager)
 *    注：本项目无需掉电高频计数；关闭 PVD 中断写 Flash 以杜绝欠压擦页破坏参数区
 * ----------------------------------------------------------------------------- */
#define APP_CFG_DATA_MAGIC_NUMBER    0x54420261u /* 2026-544 专属 Flash 校验魔数 */
#define APP_CFG_DATA_STRUCT_VERSION  5u          /* 参数结构体版本号 (V5: 默认满格 2500g + ZoneConfig[10] + 0x31 交互调参) */
#define APP_CFG_ENABLE_PVD_PROTECT   0           /* 关闭 PVD 掉电写盘，避免欠压擦除末页 */
#define APP_CFG_ENABLE_PVD_COUNT_LOG 0           /* 关闭倒数第 2 页免擦除计数日志 */

#endif /* __APP_CFG_H */
