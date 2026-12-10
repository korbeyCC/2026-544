/**
 * @file    app_ble_proto.h
 * @brief   2026-544 蓝牙 BLE 二进制通信协议解析与调度接口 (V1.1)
 * @details 严格遵循《2026-544_软件需求与蓝牙通信协议规格书_V1.1.md》第 6 章：
 *          - 帧格式：HEADER(2B: 下行 AA 55 / 上行 55 AA) + SEQ(1B) + CMD(1B) + LEN(1B) + PAYLOAD(0~120B) + CRC16(2B, Modbus LE)；
 *          - 基于 SPSC 无锁环形缓冲 (RingBuf_Peek + RingBuf_Drop) 零拷贝五道防线滑窗解帧；
 *          - 完整支持 0x01 / 0x10~0x12 / 0x20~0x23 / 0x30~0x32 / 0xFE 全部指令与主动推送限流。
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
 * 1. 固件版本与 V1.1 协议常量定义
 * ============================================================================= */
#define APP_FW_VER_MAJOR         1u /* 固件主版本号 (0x01 返回 [Major, Minor]) */
#define APP_FW_VER_MINOR         1u /* 固件次版本号 */

#define BLE_PROTO_RX_HDR0        0xAAu /* 下行帧头字节 0 (APP -> MCU) */
#define BLE_PROTO_RX_HDR1        0x55u /* 下行帧头字节 1 (APP -> MCU) */
#define BLE_PROTO_TX_HDR0        0x55u /* 上行帧头字节 0 (MCU -> APP) */
#define BLE_PROTO_TX_HDR1        0xAAu /* 上行帧头字节 1 (MCU -> APP) */

#define BLE_PROTO_MAX_PAYLOAD    120u /* 协议规定单帧最大 PAYLOAD 字节数 */
#define BLE_PROTO_FRAME_OVERHEAD 7u   /* HEADER(2) + SEQ(1) + CMD(1) + LEN(1) + CRC16(2) */
#define BLE_PROTO_MAX_FRAME_LEN  (BLE_PROTO_MAX_PAYLOAD + BLE_PROTO_FRAME_OVERHEAD)
#define BLE_PROTO_EVT_BATCH_MAX  11u /* 0x21 / 0x22 单帧最多携带事件条数 (3 + 11*10 = 113B) */

/* V1.1 命令字枚举 */
typedef enum {
    BLE_CMD_GET_DEV_INFO  = 0x01u, /* 查询设备固定信息 */
    BLE_CMD_GET_BATT_INFO = 0x02u, /* 查询电池电量与充电状态 */
    BLE_CMD_SET_SOLID     = 0x10u, /* 设置单色常亮模式 */
    BLE_CMD_SET_BREATH   = 0x11u, /* 设置单色呼吸模式 */
    BLE_CMD_SET_MULTI    = 0x12u, /* 设置多色变幻模式 */
    BLE_CMD_CFG_REPORT   = 0x20u, /* 配置压感上报模式 */
    BLE_CMD_PUSH_EVENT   = 0x21u, /* 压感变化主动推送 (MCU -> APP) */
    BLE_CMD_PULL_EVENTS  = 0x22u, /* 拉取并清空压感缓存 */
    BLE_CMD_GET_SNAPSHOT = 0x23u, /* 查询 10 路压感实时快照 */
    BLE_CMD_ZONE_CFG     = 0x30u, /* 读写单光区校准参数 (RAM) / 一键归零 */
    BLE_CMD_LIGHT_TUNING = 0x31u, /* 读写压感交互调参 (RAM) */
    BLE_CMD_SYS_STORAGE  = 0x32u, /* 系统参数保存与重置 (Flash) */
    BLE_CMD_COMMON_ACK   = 0xFEu  /* 通用状态应答帧 */
} APP_BLE_Cmd_t;

/* 0xFE 通用应答错误码枚举 */
typedef enum {
    BLE_STATUS_OK          = 0x00u, /* 成功 */
    BLE_STATUS_ERR_CRC     = 0x01u, /* CRC16 校验失败 */
    BLE_STATUS_ERR_PARAM   = 0x02u, /* 参数越界或长度不合法 */
    BLE_STATUS_ERR_CMD     = 0x03u, /* 不支持的命令字 */
    BLE_STATUS_ERR_BUSY    = 0x04u, /* 系统忙碌 / 当前状态禁止 */
    BLE_STATUS_ERR_STORAGE = 0x05u  /* Flash 存储写入失败 */
} APP_BLE_Status_t;

#if APP_CFG_ENABLE_DEBUG_WATCH
/* =============================================================================
 * 2. Keil Debug 实时观测结构体与开关 (受 APP_CFG_ENABLE_DEBUG_WATCH 控制)
 * ============================================================================= */
typedef struct {
    char module_ver[32];        /* 开机自动查询到的 HF-BL500 固件版本 (AT:VER?) */
    char module_mac[24];        /* 开机自动查询到的 HF-BL500 蓝牙 MAC (AT:MAC?) */
    uint32_t rx_frame_ok_cnt;   /* 协议 CRC 校验通过的有效下行帧计数 */
    uint32_t tx_frame_cnt;      /* 上行发送总帧数 (含应答与主动推送) */
    uint32_t push_frame_cnt;    /* 0x21 压感变化主动推送帧计数 */
    uint32_t crc_err_cnt;       /* CRC16 校验失败帧计数 */
    uint32_t proto_err_cnt;     /* 参数非法 / 未知命令错误计数 */
    uint32_t at_reply_cnt;      /* 收到模块 AT: 应答次数 */
    uint8_t last_rx_seq;        /* 最近一次有效下行帧 SEQ */
    uint8_t last_rx_cmd;        /* 最近一次有效下行帧 CMD */
    uint8_t last_rx_len;        /* 最近一次有效下行帧 PAYLOAD 长度 */
    uint8_t report_mode;        /* 当前 0x20 上报模式 (0=关闭, 1=推送+缓存) */
    uint16_t push_interval_ms;  /* 当前 0x21 主动推送最小间隔 (ms) */
    BSP_BLE_Stats_t uart_stats; /* 底层串口收发与错误自愈统计快照 */
} APP_BLE_DebugView_t;

extern APP_BLE_DebugView_t g_ble_debug;     /* Keil Watch 蓝牙协议调试看板 */
extern volatile uint8_t g_ble_query_at_cmd; /* 写 1 触发重查 AT:MAC? / AT:VER? */
#endif

/* =============================================================================
 * 3. 导出函数接口
 * ============================================================================= */

/**
 * @brief  初始化蓝牙协议模块、创建高优先级接收解析任务并绑定到底层 DMA 通知
 * @param  无
 * @retval 无
 */
void APP_BLE_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_BLE_PROTO_H */
