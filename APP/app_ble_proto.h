/**
 * @file    app_ble_proto.h
 * @brief   2026-544 蓝牙透传任务与协议隔离层接口 (阶段 2.3：底层自检与透传回显基座)
 * @details 支持在 Keil Debug Watch 窗口实时观测以下全局变量：
 *          - g_ble_debug       : 模块版本/MAC、收发统计、最近收到的数据 (ASCII & HEX)
 *          - g_ble_echo_enable : 1=透传测试回显模式 (手机发啥回啥); 0=静默只接收
 *          - g_ble_query_at_cmd: 写 1 立即向 HF-BL500 发送一次 AT:MAC? 查询
 */

#ifndef __APP_BLE_PROTO_H
#define __APP_BLE_PROTO_H

#include "app_cfg.h"
#include "bsp_ble_uart.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. Keil Debug 实时观测结构体
 * ============================================================================= */
typedef struct {
    char            module_ver[32];    /* 开机自动查询到的 HF-BL500 固件版本 (AT:VER?) */
    char            module_mac[24];    /* 开机自动查询到的 HF-BL500 蓝牙 MAC (AT:MAC?) */
    char            last_rx_ascii[64]; /* 最近一次收到的串口数据文本视图 (便于 Watch 直接看) */
    uint8_t         last_rx_raw[32];   /* 最近一次收到的前 32 字节原始 HEX 数据 */
    uint16_t        last_rx_len;       /* 最近一次收到的数据包长度 */
    uint32_t        rx_pkt_cnt;        /* 任务成功消费的数据批次计数 */
    uint32_t        at_reply_cnt;      /* 收到模块 AT: 应答次数 */
    BSP_BLE_Stats_t uart_stats;        /* 底层串口收发与错误自愈统计快照 */
} APP_BLE_DebugView_t;

/* =============================================================================
 * 2. Keil Watch 实时观测与调试开关变量
 * ============================================================================= */
extern APP_BLE_DebugView_t g_ble_debug;        /* Keil Watch 蓝牙调试看板 */
extern volatile uint8_t    g_ble_echo_enable;  /* 1=开启手机透传原样回显测试, 0=关闭 */
extern volatile uint8_t    g_ble_query_at_cmd; /* 写 1 触发重查 AT:MAC? / AT:VER? */

/* =============================================================================
 * 3. 导出函数接口
 * ============================================================================= */

/**
 * @brief  初始化蓝牙应用模块、创建高优先级接收解析任务并绑定到底层 DMA 通知
 * @param  无
 * @retval 无
 */
void APP_BLE_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_BLE_PROTO_H */
