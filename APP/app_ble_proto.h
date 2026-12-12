/**
 * @file    app_ble_proto.h
 * @brief   2026-544 蓝牙 BLE 二进制通信协议解析与调度接口 (V1.1)
 * @details 严格遵循《2026-544_软件需求与蓝牙通信协议规格书_V1.1.md》第 6 章：
 *          - 帧格式：HEADER(2B: 下行 AA 55 / 上行 55 AA) + SEQ(1B) + CMD(1B) + LEN(1B) + PAYLOAD(0~120B) + CRC16(2B, Modbus BE)；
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
#define BLE_PROTO_MAX_FRAME_LEN      (BLE_PROTO_MAX_PAYLOAD + BLE_PROTO_FRAME_OVERHEAD)
#define BLE_PROTO_EVT_BATCH_MAX      11u    /* 0x21 / 0x22 单帧最多携带事件条数 (3 + 11*10 = 113B) */
#define BLE_PROTO_PARTIAL_TIMEOUT_MS 500u   /* 半包等待超时时间 (ms)，超时丢弃伪帧头 */
#define BLE_PROTO_TX_TIMEOUT_MS      40u    /* DMA 发送等待超时时间 (ms) */
#define BLE_PROTO_DEFAULT_PUSH_MS    100u   /* 0x21 主动推送默认最小间隔 (ms) */
#define BLE_PROTO_MIN_PUSH_MS        20u    /* 0x21 主动推送允许的最小间隔下限 (ms) */
#define BLE_PROTO_MAX_PUSH_MS        10000u /* 0x21 主动推送允许的最小间隔上限 (ms) */

/* =============================================================================
 * V1.1 命令字与收发载荷速查表 (所有多字节整数与 CRC16 统一为大端序 Big-Endian，高字节在前)
 *   - 通用帧格式: HEADER(2B) + SEQ(1B) + CMD(1B) + LEN(1B) + PAYLOAD(N B) + CRC16(2B)
 *   - 下行帧头 HEADER = AA 55 (APP -> MCU)，上行帧头 HEADER = 55 AA (MCU -> APP)
 * ============================================================================= */
typedef enum {
    /**
     * @brief 0x01 查询设备固定信息
     * - 下行 (LEN=0) : 无载荷
     * - 上行 (CMD=0x01, LEN=17):
     *     [0..1]   fw_ver   (2B): 固件版本号 [主版本, 次版本] (如 01 01 = V1.1)
     *     [2..13]  mcu_uid (12B): 单片机出厂 96 位全球唯一 ID (UID_BASE)
     *     [14]     zone_cnt (1B): 压感/光区总数 (固定 10)
     *     [15..16] led_cnt  (2B): 灯珠总数 (固定 150 = 00 96)
     */
    BLE_CMD_GET_DEV_INFO  = 0x01u,

    /**
     * @brief 0x02 查询电池电量与充电状态 (无阻塞读取 SW6106 后台快照)
     * - 下行 (LEN=0) : 无载荷
     * - 上行 (CMD=0x02, LEN=12):
     *     [0]      online     (1B): 电源芯片 SW6106 在线状态 (1=通信正常, 0=离线/无应答)
     *     [1]      soc_pct    (1B): 剩余电量百分比 (0~100%; 离线固定 0xFF)
     *     [2]      chg_state  (1B): 充电状态 (0=未充电, 1=5V普通充电, 2=PD/高压快充, 3=已充满)
     *     [3]      typec_role (1B): Type-C 接口角色 (0=未连接, 1=受电/接充电器, 2=对外供电)
     *     [4..5]   vbat_mv    (2B): 锂电池当前电压 (单位 mV, 如 4200 = 4.20V)
     *     [6..7]   vout_mv    (2B): Type-C 端口电压 VOUT (单位 mV, 如 5000/9000/12000)
     *     [8..9]   ichg_ma    (2B): 当前充电电流 ICharge (单位 mA)
     *     [10..11] ntc_mv     (2B): 电池 NTC 热敏电阻采样电压 (单位 mV, 备用透传给 APP 换算温度)
     */
    BLE_CMD_GET_BATT_INFO = 0x02u,

    /**
     * @brief 0x10 设置传统模式 —— 单色常亮 (固件固定 500ms 平滑渐变)
     * - 下行 (LEN=6):
     *     [0..2]   R/G/B      (3B): 目标颜色红/绿/蓝分量 (各 0~255)
     *     [3]      bri        (1B): 目标亮度百分比 (0~100%)
     *     [4..5]   duration_s (2B): 最长持续时间 (单位秒, 0 或超 1800 自动钳位为 1800s)
     * - 上行: 0xFE 通用应答帧 [0x10, 状态码]
     */
    BLE_CMD_SET_SOLID     = 0x10u,

    /**
     * @brief 0x11 设置传统模式 —— 单色呼吸
     * - 下行 (LEN=9):
     *     [0..2]   R/G/B      (3B): 目标颜色红/绿/蓝分量 (各 0~255)
     *     [3]      bri_min    (1B): 呼吸最暗亮度/谷底亮度 (0~100%)
     *     [4]      bri_max    (1B): 呼吸最亮亮度/波峰亮度 (0~100%, 需 >= bri_min)
     *     [5..6]   period_ms  (2B): 单次完整呼吸周期 (单位 ms, 限制 500~20000)
     *     [7..8]   duration_s (2B): 最长持续时间 (单位秒, 钳位 <= 1800s)
     * - 上行: 0xFE 通用应答帧 [0x11, 状态码]
     */
    BLE_CMD_SET_BREATH    = 0x11u,

    /**
     * @brief 0x12 设置传统模式 —— 多色变幻 (支持 2~16 色循环)
     * - 下行 (LEN=7+3*count):
     *     [0]      count      (1B): 参与循环的颜色个数 (2~16)
     *     [1]      sub_mode   (1B): 切换子模式 (0=150ms快速切色, 1=全程无极过渡, 2=呼吸谷底无感换色)
     *     [2]      bri        (1B): 整体亮度百分比 (0~100%)
     *     [3..4]   step_ms    (2B): 每个颜色停留/过渡时长 (单位 ms, 限制 200~30000)
     *     [5..6]   duration_s (2B): 最长持续时间 (单位秒, 钳位 <= 1800s)
     *     [7..]    colors   (3*N B): 依次排列的各色 RGB 值 [R0,G0,B0, R1,G1,B1, ...]
     * - 上行: 0xFE 通用应答帧 [0x12, 状态码]
     */
    BLE_CMD_SET_MULTI     = 0x12u,

    /**
     * @brief 0x13 休眠与唤醒灯带
     * - 下行 (LEN=1):
     *     [0]      action     (1B): 0=休眠熄灯(渐变熄灭后自动断电 PA8), 1=唤醒灯带(上电并恢复默认 0x11 白呼吸)
     * - 上行: 0xFE 通用应答帧 [0x13, 状态码]
     */
    BLE_CMD_SET_SLEEP     = 0x13u,

    /**
     * @brief 0x20 配置压感变化上报与本地缓存模式
     * - 下行 (LEN=5):
     *     [0]      mode            (1B): 工作模式 (0=关闭推送与缓存, 1=主动推送+本地缓存同时开启)
     *     [1..2]   deadzone        (2B): 压力变化死区阈值 (千分比 1~500, 默认 20 即变化 >= 2% 才上报)
     *     [3..4]   min_interval_ms (2B): 0x21 主动推送最小间隔 (单位 ms, 限流防刷屏, 默认 100ms)
     * - 上行: 0xFE 通用应答帧 [0x20, 状态码]
     */
    BLE_CMD_CFG_REPORT    = 0x20u,

    /**
     * @brief 0x21 压感变化主动推送 (仅上行 MCU -> APP, 序号自增, 受 0x20 间隔限流)
     * - 上行 (CMD=0x21, LEN=3+10*item_cnt):
     *     [0]      remain_cnt (1B): 剩余未读条数 (主动推送帧固定填 0)
     *     [1]      drop_cnt   (1B): 缓存满导致溢出丢弃的累计条数 (上限 255)
     *     [2]      item_cnt   (1B): 本帧携带的事件条数 (1~11)
     *     [3..]    items (每条 10B, 共 item_cnt 条), 单条字段定义:
     *                [+0..3] timestamp_ms (4B): 相对开机毫秒时间戳 (HAL_GetTick, 单位 ms)
     *                [+4]    zone_id      (1B): 触发按压的压感/光区编号 (0~9)
     *                [+5]    theta_deg    (1B): 该光区中心的球面极角/纬度 (0~180°: 0°=球顶, 90°=赤道, 180°=球底)
     *                [+6..7] phi_deg      (2B): 该光区中心的球面方位角/经度 (0~359°: 绕球体赤道一圈)
     *                [+8..9] pressure     (2B): 归一化按压力度 (0~1000‰, 对应 0.000~1.000 满量程)
     */
    BLE_CMD_PUSH_EVENT    = 0x21u,

    /**
     * @brief 0x22 拉取本地 64 条压感事件离线缓存
     * - 下行 (LEN=1):
     *     [0]      clear_after_read (1B): 读取后是否清空本次返回的数据 (1=读完弹出清除, 0=仅预览不清除)
     * - 上行 (CMD=0x22, LEN=3+10*item_cnt):
     *     [0]      remain_cnt (1B): 本次读完后本地缓存还剩多少条未读 (0~64)
     *     [1]      drop_cnt   (1B): 自上次清空以来因缓存满丢弃的条数 (上限 255)
     *     [2]      item_cnt   (1B): 本帧实际返回的事件条数 (0~11)
     *     [3..]    items (每条 10B): 单条字段与 0x21 完全一致 (时间戳/光区号/极角/经度/归一化压力)
     */
    BLE_CMD_PULL_EVENTS   = 0x22u,

    /**
     * @brief 0x23 查询 10 路压感实时快照 (产测/标定/联调用)
     * - 下行 (LEN=0) : 无载荷
     * - 上行 (CMD=0x23, LEN=41):
     *     [0]      zone_cnt (1B): 通道总数 (固定 10)
     *     [1..40]  10 组 × 4B   : 按通道 0~9 依次排列，每组包含:
     *                [+0..1] pressure (2B): 当前归一化按压力度 (0~1000‰)
     *                [+2..3] adc_raw  (2B): 当前 12 位原始 ADC 采样值 (0~4095)
     */
    BLE_CMD_GET_SNAPSHOT  = 0x23u,

    /**
     * @brief 0x30 读写单光区压感校准参数 (仅改 RAM 立即生效, 掉电保存请发 0x32)
     * - 下行:
     *     op=0 读取 (LEN=2): [0] + zone_id(1B: 光区编号 0~9)
     *     op=1 写RAM (LEN=9):
     *       [0]    op          (1B): 固定 1
     *       [1]    zone_id     (1B): 光区编号 (0~9)
     *       [2]    sensor_type (1B): 薄膜压感型号 (0=大圆片 RP-C30-ST, 1=小褐片 RF-C18.3-ST)
     *       [3..4] adc_min     (2B): 静态零点去皮 ADC 值 (0~4000, 空载底噪基准)
     *       [5..6] force_max_g (2B): 归一化 1000‰ 对应的满格手按克数 (100~20000g, 默认 2000g)
     *       [7..8] curve_k     (2B): 灵敏度补偿倍率 (50~5000‰, 1000=1.000倍)
     *     op=2 归零 (LEN=1/2): [2] (+ 可选忽略字节) —— 一键用当前空载 ADC 归零全部 10 路 adc_min
     * - 上行:
     *     op=0 回 (CMD=0x30, LEN=8): zone_id(1B) + sensor_type(1B) + adc_min(2B)
     *                                + force_max_g(2B) + curve_k(2B)
     *     op=1/2 回 0xFE 通用应答帧 [0x30, 状态码]
     */
    BLE_CMD_ZONE_CFG      = 0x30u,

    /**
     * @brief 0x31 读写 5 项压感灯光交互调参 (仅改 RAM 立即生效, 掉电保存请发 0x32)
     * - 下行:
     *     op=0 读取 (LEN=1) : [0]
     *     op=1 写RAM (LEN=11):
     *       [0]     op               (1B): 固定 1
     *       [1..2]  press_active_th  (2B): 有效按下判定门限 (1~500‰, 默认 20 即 2%)
     *       [3..4]  ripple_delta_th  (2B): 继续加压触发新涟漪的压力增量 (1~500‰, 默认 20)
     *       [5..6]  unlock_remain_pm (2B): 回退解锁剩余比例 (50~900‰, 默认 300 即较峰值回落 70% 解锁)
     *       [7..8]  ripple_guard_ms  (2B): 全局涟漪防连发保护窗时长 (0~2000ms, 默认 200ms)
     *       [9..10] whiten_coeff_pm  (2B): 受压光区局部泛白倍率 (0~5000‰, 默认 3000 即 3.0倍)
     * - 上行:
     *     op=0 回 (CMD=0x31, LEN=10): 上述 5 个 uint16_t 依次排列 (共 10B)
     *     op=1 回 0xFE 通用应答帧 [0x31, 状态码]
     */
    BLE_CMD_LIGHT_TUNING  = 0x31u,

    /**
     * @brief 0x32 系统参数 Flash 掉电保存与恢复出厂
     * - 下行 (LEN=1):
     *     [0]      action (1B): 0=一键将当前全部参数写入 Flash 掉电保存
     *                           1=全部参数恢复出厂默认并存 Flash (含 10 路光区标定 + 5 项调参)
     *                           2=仅恢复 5 项交互调参为默认并存 Flash (保留已标定的 10 路光区)
     * - 上行: 0xFE 通用应答帧 [0x32, 状态码]
     */
    BLE_CMD_SYS_STORAGE   = 0x32u,

    /**
     * @brief 0xFE 通用状态应答帧 (仅上行 MCU -> APP)
     * - 上行 (CMD=0xFE, LEN=2):
     *     [0]      ack_cmd (1B): 被应答的原始下行命令字
     *     [1]      status  (1B): 执行结果错误码 APP_BLE_Status_t
     *                            (0x00成功 / 0x01CRC错 / 0x02参数错 / 0x03未知命令 / 0x04忙 / 0x05存盘失败)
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
