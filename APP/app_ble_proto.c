/**
 * @file    app_ble_proto.c
 * @brief   2026-544 蓝牙 BLE 二进制通信协议解析与调度实现 (V1.1)
 * @details 核心架构：
 *          1. 直接消费 BSP_BLE_GetRxRing() SPSC 无锁环形缓冲，使用 RingBuf_Peek + RingBuf_Drop
 *             实现五道防线零拷贝滑窗解帧（防断包、防粘包、防伪帧头、防半包死等）；
 *          2. 完整实现 V1.1 协议全部 12 个命令字 (0x01 / 0x10~0x12 / 0x20~0x23 / 0x30~0x32 / 0xFE)；
 *          3. 0x20=1 时通过独立推送游标按 min_interval_ms 限流发送 0x21，与 0x22 离线缓存互不干扰；
 *          4. 开发态 (APP_CFG_ENABLE_DEBUG_WATCH=1) 顺带兼容开机 AT:VER?/AT:MAC? 探测与 Keil 看板。
 */

#include "app_ble_proto.h"
#include "app_main.h"
#include "app_fsr.h"
#include "app_battery.h"
#include "app_light_engine.h"
#include "app_sphere_cfg.h"
#include "crc16.h"

#if PLUG_ENABLE_STORAGE
    #include "app_Data.h"
#endif

#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* =============================================================================
 * 1. 内部常量与协议运行上下文 (静态分配避免占用 1KB 任务栈)
 * ============================================================================= */
#define BLE_PROTO_PARTIAL_TIMEOUT_MS 500u   /* 半包等待超时时间 (ms)，超时丢弃伪帧头 */
#define BLE_PROTO_TX_TIMEOUT_MS      40u    /* DMA 发送等待超时时间 (ms) */
#define BLE_PROTO_DEFAULT_PUSH_MS    100u   /* 0x21 主动推送默认最小间隔 (ms) */
#define BLE_PROTO_MIN_PUSH_MS        20u    /* 0x21 主动推送允许的最小间隔下限 (ms) */
#define BLE_PROTO_MAX_PUSH_MS        10000u /* 0x21 主动推送允许的最小间隔上限 (ms) */

/* 协议收发与业务工作区 (仅由 APP_BLE_Task 单任务独占访问) */
static uint8_t s_rx_frame[BLE_PROTO_MAX_FRAME_LEN];
static uint8_t s_tx_frame[BLE_PROTO_MAX_FRAME_LEN];
static APP_FSR_Event_t s_evt_batch[BLE_PROTO_EVT_BATCH_MAX];
static APP_Rgb8_t s_multi_colors[APP_TRAD_MAX_COLORS];

/* 0x20 / 0x21 压感上报控制状态 */
static uint8_t s_report_mode       = 0u;                        /* 0=关闭, 1=推送+缓存 */
static uint16_t s_push_interval_ms = BLE_PROTO_DEFAULT_PUSH_MS; /* 主动推送最小间隔 */
static uint32_t s_last_push_ms     = 0u;                        /* 上次主动推送时刻 */
static uint8_t s_push_seq          = 0u;                        /* 主动推送自增序号 */

/* 半包超时守护状态 */
static bool s_partial_waiting      = false;
static uint32_t s_partial_start_ms = 0u;
static uint32_t s_partial_last_len = 0u;

/* 任务声明 */
static void APP_BLE_Task(void *pvParameters);

#if APP_CFG_ENABLE_DEBUG_WATCH
/* =============================================================================
 * 2. 调试看板与开机 AT 探测 (仅 APP_CFG_ENABLE_DEBUG_WATCH == 1 时编译)
 * ============================================================================= */
APP_BLE_DebugView_t g_ble_debug;
volatile uint8_t g_ble_query_at_cmd = 0u;

static char s_at_line_buf[64];
static uint8_t s_at_line_len = 0u;

/**
 * @brief  解析完整的一行模块 AT 应答 (如 AT:VER-xxx / AT:MAC-xxx) 并写入调试看板
 * @param  line: 去除 \r\n 后以 '\0' 结尾的文本行
 * @retval 无
 */
static void Ble_HandleAtLine(const char *line)
{
    g_ble_debug.at_reply_cnt++;

    if (strncmp(line, "AT:VER-", 7u) == 0) {
        strncpy(g_ble_debug.module_ver, line + 7u, sizeof(g_ble_debug.module_ver) - 1u);
        g_ble_debug.module_ver[sizeof(g_ble_debug.module_ver) - 1u] = '\0';
    } else if (strncmp(line, "AT:MAC-", 7u) == 0) {
        strncpy(g_ble_debug.module_mac, line + 7u, sizeof(g_ble_debug.module_mac) - 1u);
        g_ble_debug.module_mac[sizeof(g_ble_debug.module_mac) - 1u] = '\0';
    }
}

/**
 * @brief  将滑窗丢弃的非帧头字节顺带喂给 AT 行解析器，兼容开机模块版本/MAC 探测
 * @param  c: 当前被滑窗跳过的字节
 * @retval 无
 */
static void Ble_FeedAtChar(uint8_t c)
{
    if (c == '\r' || c == '\n') {
        if (s_at_line_len >= 3u && strncmp(s_at_line_buf, "AT:", 3u) == 0) {
            s_at_line_buf[s_at_line_len] = '\0';
            Ble_HandleAtLine(s_at_line_buf);
        }
        s_at_line_len = 0u;
    } else if (c >= 0x20u && c <= 0x7Eu) {
        if (s_at_line_len < (sizeof(s_at_line_buf) - 1u)) {
            s_at_line_buf[s_at_line_len++] = (char)c;
        } else {
            s_at_line_len = 0u;
        }
    } else {
        s_at_line_len = 0u;
    }
}

/**
 * @brief  向 HF-BL500 发送开机自检 AT 指令 (查询固件版本与 MAC 地址)
 * @param  无
 * @retval 无
 */
static void Ble_SendBootAtProbe(void)
{
    static const uint8_t k_cmd_ver[] = "AT:VER?\r\n";
    static const uint8_t k_cmd_mac[] = "AT:MAC?\r\n";

    (void)BSP_BLE_Send(k_cmd_ver, (uint16_t)(sizeof(k_cmd_ver) - 1u), BLE_PROTO_TX_TIMEOUT_MS);
    vTaskDelay(pdMS_TO_TICKS(60u));
    (void)BSP_BLE_Send(k_cmd_mac, (uint16_t)(sizeof(k_cmd_mac) - 1u), BLE_PROTO_TX_TIMEOUT_MS);
}
#endif /* APP_CFG_ENABLE_DEBUG_WATCH */

/* =============================================================================
 * 3. 大端编解码与通用上行组帧发送工具 (全协议统一 Big-Endian，高字节在前)
 * ============================================================================= */

/**
 * @brief  从字节缓冲区按大端序读取 16 位无符号整数 (高字节在前)
 * @param  p: 源字节指针 (至少 2 字节)
 * @retval 读取到的 uint16_t 值
 */
static uint16_t Ble_ReadU16BE(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/**
 * @brief  向字节缓冲区按大端序写入 16 位无符号整数 (高字节在前)
 * @param  p  : 目标字节指针 (至少 2 字节)
 * @param  val: 待写入的 uint16_t 值
 * @retval 无
 */
static void Ble_WriteU16BE(uint8_t *p, uint16_t val)
{
    p[0] = (uint8_t)((val >> 8) & 0xFFu);
    p[1] = (uint8_t)(val & 0xFFu);
}

/**
 * @brief  向字节缓冲区按大端序写入 32 位无符号整数 (高字节在前)
 * @param  p  : 目标字节指针 (至少 4 字节)
 * @param  val: 待写入的 uint32_t 值
 * @retval 无
 */
static void Ble_WriteU32BE(uint8_t *p, uint32_t val)
{
    p[0] = (uint8_t)((val >> 24) & 0xFFu);
    p[1] = (uint8_t)((val >> 16) & 0xFFu);
    p[2] = (uint8_t)((val >> 8) & 0xFFu);
    p[3] = (uint8_t)(val & 0xFFu);
}

/**
 * @brief  组装上行二进制协议帧 (55 AA + SEQ + CMD + LEN + PAYLOAD + CRC16) 并经 DMA 发送
 * @param  seq    : 帧序号 (应答帧原样回传请求 SEQ，主动推送帧自增)
 * @param  cmd    : 命令字
 * @param  payload: 载荷指针 (len == 0 时可传 NULL)
 * @param  len    : 载荷长度 (0 ~ BLE_PROTO_MAX_PAYLOAD)
 * @retval true-发送提交成功; false-长度非法或 DMA 忙超时
 */
static bool Ble_SendFrame(uint8_t seq, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    if (len > BLE_PROTO_MAX_PAYLOAD) {
        return false;
    }

    s_tx_frame[0] = BLE_PROTO_TX_HDR0;
    s_tx_frame[1] = BLE_PROTO_TX_HDR1;
    s_tx_frame[2] = seq;
    s_tx_frame[3] = cmd;
    s_tx_frame[4] = len;

    if (len > 0u && payload != NULL) {
        memcpy(&s_tx_frame[5], payload, len);
    }

    uint16_t crc = CRC16_Modbus(&s_tx_frame[2], (uint16_t)(3u + (uint16_t)len));
    Ble_WriteU16BE(&s_tx_frame[5u + len], crc);

    bool ok = BSP_BLE_Send(s_tx_frame,
                           (uint16_t)(BLE_PROTO_FRAME_OVERHEAD + (uint16_t)len),
                           BLE_PROTO_TX_TIMEOUT_MS);
#if APP_CFG_ENABLE_DEBUG_WATCH
    if (ok) {
        g_ble_debug.tx_frame_cnt++;
    }
#endif
    return ok;
}

/**
 * @brief  发送 0xFE 通用状态应答帧
 * @param  seq    : 原请求帧序号
 * @param  ack_cmd: 被应答的原始命令字
 * @param  status : 状态错误码 (APP_BLE_Status_t)
 * @retval 无
 */
static void Ble_SendAck(uint8_t seq, uint8_t ack_cmd, APP_BLE_Status_t status)
{
    uint8_t body[2];
    body[0] = ack_cmd;
    body[1] = (uint8_t)status;

#if APP_CFG_ENABLE_DEBUG_WATCH
    if (status != BLE_STATUS_OK && status != BLE_STATUS_ERR_CRC) {
        g_ble_debug.proto_err_cnt++;
    }
#endif
    (void)Ble_SendFrame(seq, (uint8_t)BLE_CMD_COMMON_ACK, body, (uint8_t)sizeof(body));
}

/**
 * @brief  将事件批次按 V1.1 格式编码并发送 0x21 推送或 0x22 拉取应答帧
 * @param  seq       : 帧序号
 * @param  cmd       : BLE_CMD_PUSH_EVENT (0x21) 或 BLE_CMD_PULL_EVENTS (0x22)
 * @param  remain_cnt: 剩余未读条数 (0x21 固定传 0)
 * @param  drop_cnt  : 溢出丢弃条数 (0 ~ 255)
 * @param  events    : 事件数组指针
 * @param  item_cnt  : 本帧事件条数 (0 ~ BLE_PROTO_EVT_BATCH_MAX)
 * @retval true-发送成功; false-发送失败
 */
static bool Ble_SendEventPacket(uint8_t seq, uint8_t cmd,
                                uint8_t remain_cnt, uint8_t drop_cnt,
                                const APP_FSR_Event_t *events, uint8_t item_cnt)
{
    uint8_t body[3u + BLE_PROTO_EVT_BATCH_MAX * 10u];

    if (item_cnt > BLE_PROTO_EVT_BATCH_MAX) {
        item_cnt = BLE_PROTO_EVT_BATCH_MAX;
    }

    body[0] = remain_cnt;
    body[1] = drop_cnt;
    body[2] = item_cnt;

    for (uint8_t i = 0u; i < item_cnt; i++) {
        uint8_t *p = &body[3u + (uint16_t)i * 10u];
        Ble_WriteU32BE(&p[0], events[i].timestamp_ms);
        p[4] = events[i].zone_id;
        p[5] = events[i].theta_deg;
        Ble_WriteU16BE(&p[6], events[i].phi_deg);
        Ble_WriteU16BE(&p[8], events[i].pressure_permille);
    }

    return Ble_SendFrame(seq, cmd, body, (uint8_t)(3u + item_cnt * 10u));
}

/* =============================================================================
 * 4. 各命令字业务处理函数 (严格对应 V1.1 规格书 6.3 节)
 * ============================================================================= */

/**
 * @brief  处理 0x01 查询设备固定信息 (响应 LEN = 17)
 * @param  seq: 请求帧序号
 * @param  len: 请求载荷长度 (必须为 0)
 * @retval 无
 */
static void Ble_HandleGetDevInfo(uint8_t seq, uint8_t len)
{
    if (len != 0u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_GET_DEV_INFO, BLE_STATUS_ERR_PARAM);
        return;
    }

    uint8_t body[17];
    body[0] = APP_FW_VER_MAJOR;
    body[1] = APP_FW_VER_MINOR;
    memcpy(&body[2], (const uint8_t *)UID_BASE, 12u); /* 96-bit MCU 全球唯一 ID */
    body[14] = SPHERE_ZONES;
    Ble_WriteU16BE(&body[15], SPHERE_LEDS);

    (void)Ble_SendFrame(seq, (uint8_t)BLE_CMD_GET_DEV_INFO, body, (uint8_t)sizeof(body));
}

/**
 * @brief  处理 0x02 查询电池电量与充电状态 (响应 LEN = 12, 无阻塞读取后台快照)
 * @param  seq: 请求帧序号
 * @param  len: 请求载荷长度 (必须为 0)
 * @retval 无
 */
static void Ble_HandleGetBattInfo(uint8_t seq, uint8_t len)
{
    if (len != 0u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_GET_BATT_INFO, BLE_STATUS_ERR_PARAM);
        return;
    }

    BSP_SW6106_Info_t info;
    APP_Battery_GetInfo(&info);

    uint8_t body[12];
    body[0] = info.online ? 1u : 0u;
    body[1] = info.soc_pct;
    body[2] = info.chg_state;
    body[3] = info.typec_role;
    Ble_WriteU16BE(&body[4],  info.vbat_mv);
    Ble_WriteU16BE(&body[6],  info.vout_mv);
    Ble_WriteU16BE(&body[8],  info.ichg_ma);
    Ble_WriteU16BE(&body[10], info.ntc_mv);

    (void)Ble_SendFrame(seq, (uint8_t)BLE_CMD_GET_BATT_INFO, body, (uint8_t)sizeof(body));
}

/**
 * @brief  处理 0x10 设置单色常亮模式 (请求 LEN = 6，固定 500ms 过渡)
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandleSetSolid(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len != 6u || p[3] > 100u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_SOLID, BLE_STATUS_ERR_PARAM);
        return;
    }

    APP_Rgb8_t color    = {p[0], p[1], p[2]};
    uint8_t bri_pct     = p[3];
    uint16_t duration_s = Ble_ReadU16BE(&p[4]);

    APP_LightEngine_SetSolid(color, bri_pct, duration_s);
    Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_SOLID, BLE_STATUS_OK);
}

/**
 * @brief  处理 0x11 设置单色呼吸模式 (请求 LEN = 9)
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandleSetBreath(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len != 9u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_BREATH, BLE_STATUS_ERR_PARAM);
        return;
    }

    uint8_t bri_min    = p[3];
    uint8_t bri_max    = p[4];
    uint16_t period_ms = Ble_ReadU16BE(&p[5]);
    uint16_t dur_s     = Ble_ReadU16BE(&p[7]);

    if (bri_min > 100u || bri_max > 100u || bri_min > bri_max ||
        period_ms < 500u || period_ms > 20000u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_BREATH, BLE_STATUS_ERR_PARAM);
        return;
    }

    APP_Rgb8_t color = {p[0], p[1], p[2]};
    APP_LightEngine_SetBreath(color, bri_min, bri_max, period_ms, dur_s);
    Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_BREATH, BLE_STATUS_OK);
}

/**
 * @brief  处理 0x12 设置多色变幻模式 (请求 LEN = 7 + 3 * count, count ∈ [2, 16])
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandleSetMulti(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len < 7u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_MULTI, BLE_STATUS_ERR_PARAM);
        return;
    }

    uint8_t count    = p[0];
    uint8_t sub_mode = p[1];
    uint8_t bri_pct  = p[2];
    uint16_t step_ms = Ble_ReadU16BE(&p[3]);
    uint16_t dur_s   = Ble_ReadU16BE(&p[5]);

    if (count < 2u || count > APP_TRAD_MAX_COLORS ||
        len != (uint8_t)(7u + count * 3u) ||
        sub_mode > 2u || bri_pct > 100u ||
        step_ms < 200u || step_ms > 30000u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_MULTI, BLE_STATUS_ERR_PARAM);
        return;
    }

    for (uint8_t i = 0u; i < count; i++) {
        s_multi_colors[i].r = p[7u + i * 3u + 0u];
        s_multi_colors[i].g = p[7u + i * 3u + 1u];
        s_multi_colors[i].b = p[7u + i * 3u + 2u];
    }

    bool ok = APP_LightEngine_SetMultiColor(s_multi_colors, count, sub_mode, bri_pct, step_ms, dur_s);
    Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_MULTI, ok ? BLE_STATUS_OK : BLE_STATUS_ERR_PARAM);
}

/**
 * @brief  处理 0x13 休眠与唤醒灯带 (请求 LEN = 1)
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandleSetSleep(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len != 1u || p[0] > 1u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_SLEEP, BLE_STATUS_ERR_PARAM);
        return;
    }

    APP_LightEngine_SetSleep(p[0] == 0u);
    Ble_SendAck(seq, (uint8_t)BLE_CMD_SET_SLEEP, BLE_STATUS_OK);
}

/**
 * @brief  处理 0x20 配置压感上报模式 (请求 LEN = 5)
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandleCfgReport(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len != 5u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_CFG_REPORT, BLE_STATUS_ERR_PARAM);
        return;
    }

    uint8_t mode         = p[0];
    uint16_t deadzone    = Ble_ReadU16BE(&p[1]);
    uint16_t interval_ms = Ble_ReadU16BE(&p[3]);

    if (mode > 1u || deadzone < 1u || deadzone > 500u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_CFG_REPORT, BLE_STATUS_ERR_PARAM);
        return;
    }

    if (interval_ms == 0u) {
        interval_ms = BLE_PROTO_DEFAULT_PUSH_MS;
    } else if (interval_ms < BLE_PROTO_MIN_PUSH_MS) {
        interval_ms = BLE_PROTO_MIN_PUSH_MS;
    } else if (interval_ms > BLE_PROTO_MAX_PUSH_MS) {
        interval_ms = BLE_PROTO_MAX_PUSH_MS;
    }

    s_report_mode      = mode;
    s_push_interval_ms = interval_ms;
    s_last_push_ms     = HAL_GetTick();

    APP_FSR_SetReportDeadzone(deadzone);
    APP_FSR_SetEventEnable(mode == 1u);

#if APP_CFG_ENABLE_DEBUG_WATCH
    g_ble_debug.report_mode      = s_report_mode;
    g_ble_debug.push_interval_ms = s_push_interval_ms;
#endif

    Ble_SendAck(seq, (uint8_t)BLE_CMD_CFG_REPORT, BLE_STATUS_OK);
}

/**
 * @brief  处理 0x22 拉取并清空压感缓存 (请求 LEN = 1)
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandlePullEvents(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len != 1u || p[0] > 1u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_PULL_EVENTS, BLE_STATUS_ERR_PARAM);
        return;
    }

    bool clear_after   = (p[0] != 0u);
    uint8_t drop_cnt   = APP_FSR_GetDropCount();
    uint8_t item_cnt   = APP_FSR_EventReadBatch(s_evt_batch, BLE_PROTO_EVT_BATCH_MAX, clear_after);
    uint8_t remain_cnt = APP_FSR_GetEventCount();

    (void)Ble_SendEventPacket(seq, (uint8_t)BLE_CMD_PULL_EVENTS,
                              remain_cnt, drop_cnt, s_evt_batch, item_cnt);
}

/**
 * @brief  处理 0x23 查询 10 路压感实时快照 (响应 LEN = 41)
 * @param  seq: 请求帧序号
 * @param  len: 请求载荷长度 (必须为 0)
 * @retval 无
 */
static void Ble_HandleGetSnapshot(uint8_t seq, uint8_t len)
{
    if (len != 0u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_GET_SNAPSHOT, BLE_STATUS_ERR_PARAM);
        return;
    }

    APP_FSR_Snapshot_t snap;
    APP_FSR_GetSnapshot(&snap);

    uint8_t body[1u + APP_FSR_CH_COUNT * 4u];
    body[0] = APP_FSR_CH_COUNT;
    for (uint8_t i = 0u; i < APP_FSR_CH_COUNT; i++) {
        uint8_t *dst = &body[1u + i * 4u];
        Ble_WriteU16BE(&dst[0], snap.norm_permille[i]);
        Ble_WriteU16BE(&dst[2], snap.adc_raw[i]);
    }

    (void)Ble_SendFrame(seq, (uint8_t)BLE_CMD_GET_SNAPSHOT, body, (uint8_t)sizeof(body));
}

/**
 * @brief  处理 0x30 读写单光区校准参数 (仅操作 RAM: op=0读, 1写RAM, 2一键归零RAM)
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandleZoneCfg(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len < 1u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_ZONE_CFG, BLE_STATUS_ERR_PARAM);
        return;
    }

    uint8_t op = p[0];

    if (op == 0u) {
        /* 读取指定光区 */
        if (len != 2u || p[1] >= APP_FSR_CH_COUNT) {
            Ble_SendAck(seq, (uint8_t)BLE_CMD_ZONE_CFG, BLE_STATUS_ERR_PARAM);
            return;
        }
        uint8_t zone_id = p[1];
        APP_FSR_ChConfig_t cfg;
        taskENTER_CRITICAL();
        cfg = g_fsr_cfg[zone_id];
        taskEXIT_CRITICAL();

        uint8_t body[8];
        body[0] = zone_id;
        body[1] = cfg.sensor_type;
        Ble_WriteU16BE(&body[2], cfg.adc_min);
        Ble_WriteU16BE(&body[4], cfg.force_max_g);
        Ble_WriteU16BE(&body[6], cfg.curve_k);
        (void)Ble_SendFrame(seq, (uint8_t)BLE_CMD_ZONE_CFG, body, (uint8_t)sizeof(body));
    } else if (op == 1u) {
        /* 写入指定光区到 RAM */
        if (len != 9u || p[1] >= APP_FSR_CH_COUNT) {
            Ble_SendAck(seq, (uint8_t)BLE_CMD_ZONE_CFG, BLE_STATUS_ERR_PARAM);
            return;
        }
        uint8_t zone_id      = p[1];
        uint8_t sensor_type  = p[2];
        uint16_t adc_min     = Ble_ReadU16BE(&p[3]);
        uint16_t force_max_g = Ble_ReadU16BE(&p[5]);
        uint16_t curve_k     = Ble_ReadU16BE(&p[7]);

        if (sensor_type > (uint8_t)APP_FSR_TYPE_RFC18 ||
            adc_min > 4000u ||
            force_max_g < 100u || force_max_g > 20000u ||
            curve_k < 50u || curve_k > 5000u) {
            Ble_SendAck(seq, (uint8_t)BLE_CMD_ZONE_CFG, BLE_STATUS_ERR_PARAM);
            return;
        }

        taskENTER_CRITICAL();
        g_fsr_cfg[zone_id].sensor_type = sensor_type;
        g_fsr_cfg[zone_id].reserved    = 0u;
        g_fsr_cfg[zone_id].adc_min     = adc_min;
        g_fsr_cfg[zone_id].force_max_g = force_max_g;
        g_fsr_cfg[zone_id].curve_k     = curve_k;
        taskEXIT_CRITICAL();

        Ble_SendAck(seq, (uint8_t)BLE_CMD_ZONE_CFG, BLE_STATUS_OK);
    } else if (op == 2u) {
        /* 一键以当前静态值归零全部 10 路 adc_min (RAM，兼容 LEN=1 或 LEN=2) */
        if (len != 1u && len != 2u) {
            Ble_SendAck(seq, (uint8_t)BLE_CMD_ZONE_CFG, BLE_STATUS_ERR_PARAM);
            return;
        }
        APP_FSR_RequestTare();
        Ble_SendAck(seq, (uint8_t)BLE_CMD_ZONE_CFG, BLE_STATUS_OK);
    } else {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_ZONE_CFG, BLE_STATUS_ERR_PARAM);
    }
}

/**
 * @brief  处理 0x31 读写压感交互调参 (仅操作 RAM: op=0读 LEN=1, op=1写RAM LEN=11)
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandleLightTuning(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len < 1u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_LIGHT_TUNING, BLE_STATUS_ERR_PARAM);
        return;
    }

    uint8_t op = p[0];

    if (op == 0u) {
        if (len != 1u) {
            Ble_SendAck(seq, (uint8_t)BLE_CMD_LIGHT_TUNING, BLE_STATUS_ERR_PARAM);
            return;
        }
        uint16_t vals[5];
        taskENTER_CRITICAL();
        vals[0] = g_light_tuning.press_active_th;
        vals[1] = g_light_tuning.ripple_delta_th;
        vals[2] = g_light_tuning.unlock_remain_pm;
        vals[3] = g_light_tuning.ripple_guard_ms;
        vals[4] = g_light_tuning.whiten_coeff_pm;
        taskEXIT_CRITICAL();

        uint8_t body[10];
        for (uint8_t i = 0u; i < 5u; i++) {
            Ble_WriteU16BE(&body[i * 2u], vals[i]);
        }
        (void)Ble_SendFrame(seq, (uint8_t)BLE_CMD_LIGHT_TUNING, body, (uint8_t)sizeof(body));
    } else if (op == 1u) {
        if (len != 11u) {
            Ble_SendAck(seq, (uint8_t)BLE_CMD_LIGHT_TUNING, BLE_STATUS_ERR_PARAM);
            return;
        }
        uint16_t press_th  = Ble_ReadU16BE(&p[1]);
        uint16_t delta_th  = Ble_ReadU16BE(&p[3]);
        uint16_t unlock_pm = Ble_ReadU16BE(&p[5]);
        uint16_t guard_ms  = Ble_ReadU16BE(&p[7]);
        uint16_t whiten_pm = Ble_ReadU16BE(&p[9]);

        if (press_th < 1u || press_th > 500u ||
            delta_th < 1u || delta_th > 500u ||
            unlock_pm < 50u || unlock_pm > 900u ||
            guard_ms > 2000u || whiten_pm > 5000u) {
            Ble_SendAck(seq, (uint8_t)BLE_CMD_LIGHT_TUNING, BLE_STATUS_ERR_PARAM);
            return;
        }

        taskENTER_CRITICAL();
        g_light_tuning.press_active_th  = press_th;
        g_light_tuning.ripple_delta_th  = delta_th;
        g_light_tuning.unlock_remain_pm = unlock_pm;
        g_light_tuning.ripple_guard_ms  = guard_ms;
        g_light_tuning.whiten_coeff_pm  = whiten_pm;
        taskEXIT_CRITICAL();

        Ble_SendAck(seq, (uint8_t)BLE_CMD_LIGHT_TUNING, BLE_STATUS_OK);
    } else {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_LIGHT_TUNING, BLE_STATUS_ERR_PARAM);
    }
}

/**
 * @brief  处理 0x32 系统参数保存与重置 (请求 LEN = 1: 0保存, 1全部重置, 2仅重置调参)
 * @param  seq: 请求帧序号
 * @param  p  : 请求载荷指针
 * @param  len: 请求载荷长度
 * @retval 无
 */
static void Ble_HandleSysStorage(uint8_t seq, const uint8_t *p, uint8_t len)
{
    if (len != 1u || p[0] > 2u) {
        Ble_SendAck(seq, (uint8_t)BLE_CMD_SYS_STORAGE, BLE_STATUS_ERR_PARAM);
        return;
    }

#if PLUG_ENABLE_STORAGE
    uint8_t action = p[0];
    bool ok        = false;

    if (action == 0u) {
        /* 一键将当前运行态光区校准与交互调参同步并落盘 Flash */
        APP_Data_SyncFromRuntime();
        ok = APP_Data_Storage();
    } else if (action == 1u) {
        /* 恢复全部参数为出厂默认并存 Flash，同步回运行态并触发一次静态归零 */
        APP_Data_ResetDefault();
        APP_Data_ApplyToRuntime();
        APP_FSR_RequestTare();
        ok = APP_Data_Storage(); /* 核验 Flash 已与默认值一致 */
    } else {
        /* 仅恢复 5 项压感交互调参并存 Flash (保留 10 路光区标定) */
        ok = APP_Data_ResetTuningDefault(true);
    }

    Ble_SendAck(seq, (uint8_t)BLE_CMD_SYS_STORAGE, ok ? BLE_STATUS_OK : BLE_STATUS_ERR_STORAGE);
#else
    (void)p;
    Ble_SendAck(seq, (uint8_t)BLE_CMD_SYS_STORAGE, BLE_STATUS_ERR_STORAGE);
#endif
}

/**
 * @brief  按命令字分发已通过 CRC16 校验的有效协议帧
 * @param  seq    : 请求帧序号
 * @param  cmd    : 命令字
 * @param  payload: 载荷首地址
 * @param  len    : 载荷长度
 * @retval 无
 */
static void Ble_DispatchFrame(uint8_t seq, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
#if APP_CFG_ENABLE_DEBUG_WATCH
    g_ble_debug.rx_frame_ok_cnt++;
    g_ble_debug.last_rx_seq = seq;
    g_ble_debug.last_rx_cmd = cmd;
    g_ble_debug.last_rx_len = len;
#endif

    switch (cmd) {
        case BLE_CMD_GET_DEV_INFO:
            Ble_HandleGetDevInfo(seq, len);
            break;

        case BLE_CMD_GET_BATT_INFO:
            Ble_HandleGetBattInfo(seq, len);
            break;

        case BLE_CMD_SET_SOLID:
            Ble_HandleSetSolid(seq, payload, len);
            break;

        case BLE_CMD_SET_BREATH:
            Ble_HandleSetBreath(seq, payload, len);
            break;

        case BLE_CMD_SET_MULTI:
            Ble_HandleSetMulti(seq, payload, len);
            break;

        case BLE_CMD_SET_SLEEP:
            Ble_HandleSetSleep(seq, payload, len);
            break;

        case BLE_CMD_CFG_REPORT:
            Ble_HandleCfgReport(seq, payload, len);
            break;

        case BLE_CMD_PULL_EVENTS:
            Ble_HandlePullEvents(seq, payload, len);
            break;

        case BLE_CMD_GET_SNAPSHOT:
            Ble_HandleGetSnapshot(seq, len);
            break;

        case BLE_CMD_ZONE_CFG:
            Ble_HandleZoneCfg(seq, payload, len);
            break;

        case BLE_CMD_LIGHT_TUNING:
            Ble_HandleLightTuning(seq, payload, len);
            break;

        case BLE_CMD_SYS_STORAGE:
            Ble_HandleSysStorage(seq, payload, len);
            break;

        default:
            Ble_SendAck(seq, cmd, BLE_STATUS_ERR_CMD);
            break;
    }
}

/* =============================================================================
 * 5. SPSC 环形缓冲五道防线零拷贝滑窗解析与 0x21 主动推送调度
 * ============================================================================= */

/**
 * @brief  在 SPSC 接收环形缓冲上执行五道防线零拷贝滑窗解帧 (循环消费直至无完整帧)
 * @param  rb: 底层蓝牙接收环形缓冲控制块指针
 * @retval 无
 */
static void Ble_ParseRingBuffer(RingBuf_t *rb)
{
    uint32_t now_ms = HAL_GetTick();

    for (;;) {
        uint32_t used = RingBuf_GetUsed(rb);
        if (used == 0u) {
            s_partial_waiting = false;
            break;
        }

        /* 防线 1 & 2: 帧头同步 (0xAA 0x55) */
        uint8_t hdr[5];
        if (used == 1u) {
            (void)RingBuf_Peek(rb, 0u, hdr, 1u);
            if (hdr[0] != BLE_PROTO_RX_HDR0) {
#if APP_CFG_ENABLE_DEBUG_WATCH
                Ble_FeedAtChar(hdr[0]);
#endif
                (void)RingBuf_Drop(rb, 1u);
                s_partial_waiting = false;
                continue;
            }
            /* 单字节 0xAA，等待下一字节凑齐帧头 */
            if (!s_partial_waiting || s_partial_last_len != used) {
                s_partial_waiting  = true;
                s_partial_start_ms = now_ms;
                s_partial_last_len = used;
            } else if ((now_ms - s_partial_start_ms) >= BLE_PROTO_PARTIAL_TIMEOUT_MS) {
                (void)RingBuf_Drop(rb, 1u);
                s_partial_waiting = false;
                continue;
            }
            break;
        }

        (void)RingBuf_Peek(rb, 0u, hdr, 2u);
        if (hdr[0] != BLE_PROTO_RX_HDR0) {
#if APP_CFG_ENABLE_DEBUG_WATCH
            Ble_FeedAtChar(hdr[0]);
#endif
            (void)RingBuf_Drop(rb, 1u);
            s_partial_waiting = false;
            continue;
        }
        if (hdr[1] != BLE_PROTO_RX_HDR1) {
            /* 仅丢弃 1 字节，避免 AA AA 55 漏掉真实帧头 */
            (void)RingBuf_Drop(rb, 1u);
            s_partial_waiting = false;
            continue;
        }

        /* 防线 3: 等待至少 5 字节读取 LEN 并校验合法范围 (0 ~ 120) */
        if (used < 5u) {
            if (!s_partial_waiting || s_partial_last_len != used) {
                s_partial_waiting  = true;
                s_partial_start_ms = now_ms;
                s_partial_last_len = used;
            } else if ((now_ms - s_partial_start_ms) >= BLE_PROTO_PARTIAL_TIMEOUT_MS) {
                (void)RingBuf_Drop(rb, 2u);
                s_partial_waiting = false;
                continue;
            }
            break;
        }

        (void)RingBuf_Peek(rb, 0u, hdr, 5u);
        uint8_t payload_len = hdr[4];
        if (payload_len > BLE_PROTO_MAX_PAYLOAD) {
            /* LEN 越界判定为伪帧头，滑过 2 字节继续搜寻 */
            (void)RingBuf_Drop(rb, 2u);
            s_partial_waiting = false;
            continue;
        }

        /* 防线 4: 半包蓄水等待 (带超时释放防死锁) */
        uint32_t total_len = (uint32_t)BLE_PROTO_FRAME_OVERHEAD + (uint32_t)payload_len;
        if (used < total_len) {
            if (!s_partial_waiting || s_partial_last_len != used) {
                s_partial_waiting  = true;
                s_partial_start_ms = now_ms;
                s_partial_last_len = used;
            } else if ((now_ms - s_partial_start_ms) >= BLE_PROTO_PARTIAL_TIMEOUT_MS) {
                (void)RingBuf_Drop(rb, 2u);
                s_partial_waiting = false;
                continue;
            }
            break;
        }

        /* 防线 5: 整帧偷看并执行 CRC-16/MODBUS 校验 (覆盖 SEQ + CMD + LEN + PAYLOAD) */
        s_partial_waiting = false;
        (void)RingBuf_Peek(rb, 0u, s_rx_frame, total_len);
        uint16_t calc_crc = CRC16_Modbus(&s_rx_frame[2], (uint16_t)(3u + (uint16_t)payload_len));
        uint16_t recv_crc = Ble_ReadU16BE(&s_rx_frame[5u + payload_len]);

        if (calc_crc != recv_crc) {
#if APP_CFG_ENABLE_DEBUG_WATCH
            g_ble_debug.crc_err_cnt++;
#endif
            Ble_SendAck(s_rx_frame[2], s_rx_frame[3], BLE_STATUS_ERR_CRC);
            /* 仅滑过 2 字节帧头，防止载荷中恰好包含合法下一帧被误吞 */
            (void)RingBuf_Drop(rb, 2u);
            continue;
        }

        /* 校验通过：零拷贝切除整帧并分发处理 */
        (void)RingBuf_Drop(rb, total_len);
        Ble_DispatchFrame(s_rx_frame[2], s_rx_frame[3], &s_rx_frame[5], payload_len);
    }
}

/**
 * @brief  按 0x20 设定的最小间隔限流执行 0x21 压感变化主动推送
 * @param  无
 * @retval 无
 */
static void Ble_ProcessEventPush(void)
{
    if (s_report_mode != 1u) {
        return;
    }

    uint32_t now_ms = HAL_GetTick();
    if ((now_ms - s_last_push_ms) < (uint32_t)s_push_interval_ms) {
        return;
    }

    uint8_t item_cnt = APP_FSR_EventReadForPush(s_evt_batch, BLE_PROTO_EVT_BATCH_MAX);
    if (item_cnt == 0u) {
        return;
    }

    uint8_t drop_cnt = APP_FSR_GetDropCount();
    if (Ble_SendEventPacket(s_push_seq++, (uint8_t)BLE_CMD_PUSH_EVENT,
                            0u, drop_cnt, s_evt_batch, item_cnt)) {
        s_last_push_ms = now_ms;
#if APP_CFG_ENABLE_DEBUG_WATCH
        g_ble_debug.push_frame_cnt++;
#endif
    }
}

/* =============================================================================
 * 6. 对外公开 API 与 FreeRTOS 高优先级解析任务
 * ============================================================================= */

/**
 * @brief  初始化蓝牙协议模块、创建高优先级接收解析任务并绑定到底层 DMA 通知
 * @param  无
 * @retval 无
 */
void APP_BLE_Init(void)
{
    TaskHandle_t ble_task_handle = NULL;

    s_report_mode      = 0u;
    s_push_interval_ms = BLE_PROTO_DEFAULT_PUSH_MS;
    s_last_push_ms     = 0u;
    s_push_seq         = 0u;
    s_partial_waiting  = false;

#if APP_CFG_ENABLE_DEBUG_WATCH
    memset(&g_ble_debug, 0, sizeof(g_ble_debug));
    g_ble_debug.push_interval_ms = s_push_interval_ms;
    s_at_line_len                = 0u;
#endif

    xTaskCreate(APP_BLE_Task,
                "APP_BLE",
                APP_CFG_STACK_BLE,
                NULL,
                APP_CFG_PRIO_BLE,
                &ble_task_handle);

    BSP_BLE_BindRxTask(ble_task_handle);
}

/**
 * @brief  蓝牙协议解帧与主动推送主任务 (ISR 事件通知唤醒 + 周期兜底)
 * @param  pvParameters: 未使用
 * @retval 无
 */
static void APP_BLE_Task(void *pvParameters)
{
    (void)pvParameters;
    RingBuf_t *rx_ring = BSP_BLE_GetRxRing();
#if APP_CFG_ENABLE_DEBUG_WATCH
    bool boot_probed = false;
#endif

    for (;;) {
#if APP_CFG_ENABLE_DEBUG_WATCH
        /* 1. 开机稳定后主动探测一次 HF-BL500 版本与 MAC */
        if (!boot_probed && APP_Startup_IsReady()) {
            vTaskDelay(pdMS_TO_TICKS(150u));
            Ble_SendBootAtProbe();
            boot_probed = true;
        }

        /* 2. 响应 Keil Watch 手动重查 AT 命令 */
        if (g_ble_query_at_cmd != 0u) {
            g_ble_query_at_cmd = 0u;
            Ble_SendBootAtProbe();
        }
#endif

        /* 3. 等待串口 DMA/IDLE 中断通知唤醒 (推送开启态 20ms 轮询，关闭态 100ms 兜底) */
        uint32_t wait_ms = (s_report_mode == 1u) ? 20u : 100u;
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));

        /* 4. 五道防线滑窗解帧并分发指令 */
        Ble_ParseRingBuffer(rx_ring);

        /* 5. 若 0x20 已开启上报，按 min_interval_ms 限流主动推送 0x21 */
        Ble_ProcessEventPush();

#if APP_CFG_ENABLE_DEBUG_WATCH
        BSP_BLE_GetStats(&g_ble_debug.uart_stats);
#endif
    }
}
