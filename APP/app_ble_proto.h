/**
 * @file    app_ble_proto.h
 * @brief   2026-544 蓝牙 BLE 二进制通信协议解析与调度接口 (V1.1)
 * @details 严格遵循《2026-544_软件需求与蓝牙通信协议规格书_V1.1.md》第 6 章：
 *          - 帧格式：HEADER(2B: 下行 AA 55 / 上行 55 AA) + SEQ(1B) + CMD(1B) + LEN(1B) + PAYLOAD(0~120B) + CRC16(2B, Modbus LE)；
 *          - 基于 SPSC 无锁环形缓冲 (RingBuf_Peek + RingBuf_Drop) 零拷贝五道防线滑窗解帧；
 *          - 完整支持 0x01~0x02 / 0x10~0x12 / 0x20~0x23 / 0x30~0x32 / 0xFE 全部指令与主动推送限流。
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

/* =============================================================================
 * V1.1 命令字与收发载荷速查表 (所有多字节整数统一为小端序 Little-Endian)
 *   - 通用帧格式: HEADER(2B) + SEQ(1B) + CMD(1B) + LEN(1B) + PAYLOAD(N B) + CRC16(2B)
 *   - 下行 HEADER = AA 55 (APP -> MCU), 上行 HEADER = 55 AA (MCU -> APP)
 * ============================================================================= */
typedef enum {
    /**
     * @brief 0x01 查询设备固定信息
     * - 下行 (LEN=0) : 无 Payload
     * - 上行 (CMD=0x01, LEN=17):
     *     [0..1]   fw_ver (2B)    : 固件版本 [Major, Minor], 如 01 01 = V1.1
     *     [2..13]  mcu_uid (12B)  : 芯片出厂 96-bit 全球唯一 ID (UID_BASE)
     *     [14]     zone_cnt (1B)  : 压感/光区数量 (固定 10)
     *     [15..16] led_cnt (2B)   : 灯珠总数 (固定 150 = 96 00)
     */
    BLE_CMD_GET_DEV_INFO  = 0x01u,

    /**
     * @brief 0x02 查询电池电量与充电状态 (无阻塞读取 SW6106 后台快照)
     * - 下行 (LEN=0) : 无 Payload
     * - 上行 (CMD=0x02, LEN=12):
     *     [0]      online (1B)    : SW6106 I2C 在线状态 (1=正常, 0=离线/无应答)
     *     [1]      soc_pct (1B)   : 电量百分比 (0~100; 离线固定 0xFF)
     *     [2]      chg_state (1B) : 充电状态 (0=未充电, 1=5V普通充, 2=PD/高压快充, 3=已充满)
     *     [3]      typec_role (1B): Type-C 角色 (0=未连接, 1=Sink受电, 2=Source对外供电)
     *     [4..5]   vbat_mv (2B)   : 电池电压 (mV)
     *     [6..7]   vout_mv (2B)   : Type-C 端口电压 VOUT (mV, 如 5000/9000/12000)
     *     [8..9]   ichg_ma (2B)   : 充电电流 ICharge (mA)
     *     [10..11] ntc_mv (2B)    : NTC 采样电压 (mV, 备用字段交由 APP 自行换算温度)
     */
    BLE_CMD_GET_BATT_INFO = 0x02u,

    /**
     * @brief 0x10 设置传统模式 —— 单色常亮 (固件固定 500ms lerp 过渡)
     * - 下行 (LEN=6) : R(1B) + G(1B) + B(1B) + bri(1B, 0~100%) + duration_s(2B, 钳位<=1800s)
     * - 上行         : 0xFE 通用应答帧 [0x10, status]
     */
    BLE_CMD_SET_SOLID     = 0x10u,

    /**
     * @brief 0x11 设置传统模式 —— 单色呼吸
     * - 下行 (LEN=9) : R(1B) + G(1B) + B(1B) + bri_min(1B, 0~100) + bri_max(1B, 0~100)
     *                  + period_ms(2B, 500~20000) + duration_s(2B, 钳位<=1800s)
     * - 上行         : 0xFE 通用应答帧 [0x11, status]
     */
    BLE_CMD_SET_BREATH    = 0x11u,

    /**
     * @brief 0x12 设置传统模式 —— 多色变幻 (2~16 色)
     * - 下行 (LEN=7+3*count): count(1B, 2~16) + sub_mode(1B: 0快切/1无极/2呼吸换色)
     *                         + bri(1B, 0~100) + step_ms(2B, 200~30000) + duration_s(2B)
     *                         + colors(3*count B: [R0,G0,B0, ...])
     * - 上行                : 0xFE 通用应答帧 [0x12, status]
     */
    BLE_CMD_SET_MULTI     = 0x12u,

    /**
     * @brief 0x20 配置压感上报与本地缓存模式
     * - 下行 (LEN=5) : mode(1B: 0关闭上报与缓存 / 1推送+缓存同时开启)
     *                  + deadzone(2B, 1~500‰) + min_interval_ms(2B, 主动推送最小间隔)
     * - 上行         : 0xFE 通用应答帧 [0x20, status]
     */
    BLE_CMD_CFG_REPORT    = 0x20u,

    /**
     * @brief 0x21 压感变化主动推送 (仅上行 MCU -> APP, SEQ 自增, 受 0x20 间隔限流)
     * - 上行 (CMD=0x21, LEN=3+10*item_cnt):
     *     [0]      remain_cnt (1B): 固定填 0
     *     [1]      drop_cnt (1B)  : 缓存满溢出丢弃累计条数 (饱和 255)
     *     [2]      item_cnt (1B)  : 本帧携带事件条数 (1~11)
     *     [3..]    items (10B × item_cnt), 每条结构:
     *                timestamp_ms(4B) + zone_id(1B, 0~9) + theta_deg(1B, 0~180°)
     *                + phi_deg(2B, 0~359°) + pressure(2B, 0~1000‰)
     */
    BLE_CMD_PUSH_EVENT    = 0x21u,

    /**
     * @brief 0x22 拉取本地 64 条压感事件缓存
     * - 下行 (LEN=1) : clear_after_read(1B: 1读取后弹出已返回条数 / 0仅预览不清空)
     * - 上行 (CMD=0x22, LEN=3+10*item_cnt):
     *     [0]      remain_cnt (1B): 本次读取后缓存剩余未读条数 (0~64)
     *     [1]      drop_cnt (1B)  : 自上次清空以来因缓存满丢弃的条数 (饱和 255)
     *     [2]      item_cnt (1B)  : 本帧携带事件条数 (0~11)
     *     [3..]    items (10B × item_cnt), 单条格式与 0x21 完全一致
     */
    BLE_CMD_PULL_EVENTS   = 0x22u,

    /**
     * @brief 0x23 查询 10 路压感实时快照 (联调/标定)
     * - 下行 (LEN=0) : 无 Payload
     * - 上行 (CMD=0x23, LEN=41):
     *     [0]      zone_cnt (1B)  : 固定 10
     *     [1..40]  10 组 × 4B     : 每组 pressure(2B, 0~1000‰) + adc_raw(2B, 0~4095)
     */
    BLE_CMD_GET_SNAPSHOT  = 0x23u,

    /**
     * @brief 0x30 读写单光区压感校准参数 (仅操作 RAM, 存盘请发 0x32)
     * - 下行:
     *     op=0 (LEN=2): [0] + zone_id(1B, 0~9) —— 读取指定光区
     *     op=1 (LEN=9): [1] + zone_id(1B) + sensor_type(1B: 0=RP-C30 / 1=RF-C18)
     *                   + adc_min(2B) + force_max_g(2B) + curve_k(2B) —— 写入 RAM
     *     op=2 (LEN=1/2): [2] (+ 可选忽略字节) —— 一键以当前静态值归零 10 路 adc_min
     * - 上行:
     *     op=0 回 (CMD=0x30, LEN=8): zone_id(1B) + sensor_type(1B) + adc_min(2B)
     *                                + force_max_g(2B) + curve_k(2B)
     *     op=1/2 回 0xFE 通用应答帧 [0x30, status]
     */
    BLE_CMD_ZONE_CFG      = 0x30u,

    /**
     * @brief 0x31 读写 5 项压感交互调参 (仅操作 RAM, 存盘请发 0x32)
     * - 下行:
     *     op=0 (LEN=1) : [0] —— 读取当前 5 项交互调参
     *     op=1 (LEN=11): [1] + press_active_th(2B, 1~500‰) + ripple_delta_th(2B, 1~500‰)
     *                    + unlock_remain_pm(2B, 50~900‰) + ripple_guard_ms(2B, 0~2000ms)
     *                    + whiten_coeff_pm(2B, 0~5000‰) —— 写入 RAM
     * - 上行:
     *     op=0 回 (CMD=0x31, LEN=10): 上述 5 个 uint16_t 依次排列 (共 10B)
     *     op=1 回 0xFE 通用应答帧 [0x31, status]
     */
    BLE_CMD_LIGHT_TUNING  = 0x31u,

    /**
     * @brief 0x32 系统参数 Flash 保存与重置
     * - 下行 (LEN=1) : action(1B: 0一键保存至Flash / 1全部恢复默认并存Flash / 2仅恢复5项调参并存Flash)
     * - 上行         : 0xFE 通用应答帧 [0x32, status]
     */
    BLE_CMD_SYS_STORAGE   = 0x32u,

    /**
     * @brief 0xFE 通用状态应答帧 (仅上行 MCU -> APP)
     * - 上行 (CMD=0xFE, LEN=2):
     *     [0]      ack_cmd (1B)   : 被应答的原始下行命令字
     *     [1]      status (1B)    : 错误码 APP_BLE_Status_t (0x00成功 / 0x01CRC错 / 0x02参数错 / 0x03未知命令 / 0x04忙 / 0x05存储失败)
     */
    BLE_CMD_COMMON_ACK    = 0xFEu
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
