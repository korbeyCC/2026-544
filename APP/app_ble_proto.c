/**
 * @file    app_ble_proto.c
 * @brief   2026-544 蓝牙透传任务与协议隔离层实现
 * @details 职责边界：
 *          - 当 APP_CFG_ENABLE_DEBUG_WATCH == 1 时：开启开机 AT 握手探测、Keil 看板与透传回显；
 *          - 当 APP_CFG_ENABLE_DEBUG_WATCH == 0 时：裁剪所有调试看板 RAM 与回显代码，仅保留协议消费主干；
 *          - 阶段 4 正式接入第 6 章二进制帧状态机时直接在本文件消费 BSP_BLE_GetRxRing() 滑窗解帧。
 */

#include "app_ble_proto.h"
#include "app_main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* 任务声明 */
static void APP_BLE_Task(void *pvParameters);

#if APP_CFG_ENABLE_DEBUG_WATCH
/* =============================================================================
 * 1. 调试看板与开关 (仅开发调试态编译，发布态 0 字节 RAM 占用)
 * ============================================================================= */
APP_BLE_DebugView_t g_ble_debug;
volatile uint8_t    g_ble_echo_enable  = 1u; /* 默认开启透传回显，便于手机实测 */
volatile uint8_t    g_ble_query_at_cmd = 0u; /* Watch 写 1 可随时手动重发 AT 查询 */

static char    s_at_line_buf[64];
static uint8_t s_at_line_len = 0u;

/**
 * @brief  解析完整的一行模块 AT 应答 (如 AT:VER-xxx / AT:MAC-xxx) 并写入调试看板
 * @param  line: 以 '\0' 结尾的去除 \r\n 后的文本行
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
 * @brief  将本批读出的字节记录到调试看板，并按 AT 应答 / 透传数据分流处理
 * @param  buf: 本批读出的字节数组
 * @param  len: 字节长度
 * @retval 无
 */
static void Ble_ConsumeDebugChunk(const uint8_t *buf, uint16_t len)
{
    g_ble_debug.rx_pkt_cnt++;
    g_ble_debug.last_rx_len = len;

    uint16_t raw_copy = (len < sizeof(g_ble_debug.last_rx_raw)) ? len : (uint16_t)sizeof(g_ble_debug.last_rx_raw);
    memset(g_ble_debug.last_rx_raw, 0, sizeof(g_ble_debug.last_rx_raw));
    memcpy(g_ble_debug.last_rx_raw, buf, raw_copy);

    uint16_t asc_copy = (len < (sizeof(g_ble_debug.last_rx_ascii) - 1u))
                        ? len : (uint16_t)(sizeof(g_ble_debug.last_rx_ascii) - 1u);
    for (uint16_t i = 0u; i < asc_copy; i++) {
        uint8_t c = buf[i];
        g_ble_debug.last_rx_ascii[i] = (c >= 0x20u && c <= 0x7Eu) ? (char)c : '.';
    }
    g_ble_debug.last_rx_ascii[asc_copy] = '\0';

    bool is_at_chunk = (len >= 3u && buf[0] == 'A' && buf[1] == 'T' && buf[2] == ':');
    for (uint16_t i = 0u; i < len; i++) {
        uint8_t c = buf[i];
        if (c == '\r' || c == '\n') {
            if (s_at_line_len >= 3u && strncmp(s_at_line_buf, "AT:", 3u) == 0) {
                s_at_line_buf[s_at_line_len] = '\0';
                Ble_HandleAtLine(s_at_line_buf);
                is_at_chunk = true;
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

    if (!is_at_chunk && g_ble_echo_enable != 0u) {
        (void)BSP_BLE_Send(buf, len, 30u);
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

    (void)BSP_BLE_Send(k_cmd_ver, (uint16_t)(sizeof(k_cmd_ver) - 1u), 30u);
    vTaskDelay(pdMS_TO_TICKS(60u));
    (void)BSP_BLE_Send(k_cmd_mac, (uint16_t)(sizeof(k_cmd_mac) - 1u), 30u);
}
#endif /* APP_CFG_ENABLE_DEBUG_WATCH */

/* =============================================================================
 * 2. 对外公开 API 与 FreeRTOS 任务实现
 * ============================================================================= */

/**
 * @brief  初始化蓝牙应用模块、创建高优先级接收解析任务并绑定到底层 DMA 通知
 * @param  无
 * @retval 无
 */
void APP_BLE_Init(void)
{
    TaskHandle_t ble_task_handle = NULL;

#if APP_CFG_ENABLE_DEBUG_WATCH
    memset(&g_ble_debug, 0, sizeof(g_ble_debug));
    s_at_line_len = 0u;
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
 * @brief  蓝牙串口数据消费与协议调度任务 (事件通知唤醒 + 100ms 周期兜底)
 * @param  pvParameters: 未使用
 * @retval 无
 */
static void APP_BLE_Task(void *pvParameters)
{
    (void)pvParameters;
    uint8_t rx_chunk[128];
#if APP_CFG_ENABLE_DEBUG_WATCH
    bool boot_probed = false;
#endif

    for (;;) {
#if APP_CFG_ENABLE_DEBUG_WATCH
        /* 1. 开机稳定后主动探测一次 AT:VER? / AT:MAC? */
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

        /* 3. 等待 ISR 通知唤醒 (超时 100ms 兜底) */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100u));

        /* 4. 消费 SPSC 无锁环形缓冲 (阶段 4 替换为 RingBuf_Peek/Drop 二进制协议滑窗解帧) */
        uint16_t n = BSP_BLE_RingRead(rx_chunk, (uint16_t)sizeof(rx_chunk));
        while (n > 0u) {
#if APP_CFG_ENABLE_DEBUG_WATCH
            Ble_ConsumeDebugChunk(rx_chunk, n);
#else
            (void)rx_chunk;
#endif
            n = BSP_BLE_RingRead(rx_chunk, (uint16_t)sizeof(rx_chunk));
        }

#if APP_CFG_ENABLE_DEBUG_WATCH
        BSP_BLE_GetStats(&g_ble_debug.uart_stats);
#endif
    }
}
