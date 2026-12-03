/**
 * @file    app_ble_proto.c
 * @brief   2026-544 蓝牙透传任务与协议隔离层实现 (阶段 2.3：SPSC 消费自检 + 透传回显)
 * @details 阶段 2.3 职责：
 *          1. 开机自动下发 AT:VER?\r\n 与 AT:MAC?\r\n 验证 MCU <-> HF-BL500 串口全双工；
 *          2. 通过 FreeRTOS 任务通知 + SPSC 无锁环形缓冲消费所有串口来包；
 *          3. 自动区分 AT: 模块应答与手机透传数据，默认开启原样回显供手机 APP 闭环实测；
 *          4. 阶段 4 正式接入第 6 章二进制帧状态机时仅需替换本文件内的数据消费逻辑。
 */

#include "app_ble_proto.h"
#include "app_main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* =============================================================================
 * 1. 全局调试看板与开关
 * ============================================================================= */
APP_BLE_DebugView_t g_ble_debug;
volatile uint8_t    g_ble_echo_enable  = 1u; /* 阶段 2.3 默认开启透传回显，便于手机实测 */
volatile uint8_t    g_ble_query_at_cmd = 0u; /* Watch 写 1 可随时手动重发 AT 查询 */

/* AT 文本行组装缓冲 (仅在单一任务 APP_BLE_Task 中使用) */
static char     s_at_line_buf[64];
static uint8_t  s_at_line_len = 0u;

/* 任务声明 */
static void APP_BLE_Task(void *pvParameters);

/* =============================================================================
 * 2. 内部辅助函数 (AT 应答识别与看板记录)
 * ============================================================================= */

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
 * @brief  将本批从 SPSC 环形缓冲取出的字节记录到调试看板，并按 AT 应答 / 透传数据分流处理
 * @param  buf: 本批读出的字节数组
 * @param  len: 字节长度
 * @retval 无
 */
static void Ble_ConsumeChunk(const uint8_t *buf, uint16_t len)
{
    g_ble_debug.rx_pkt_cnt++;
    g_ble_debug.last_rx_len = len;

    /* 1. 保存前 32 字节原始 HEX */
    uint16_t raw_copy = (len < sizeof(g_ble_debug.last_rx_raw)) ? len : (uint16_t)sizeof(g_ble_debug.last_rx_raw);
    memset(g_ble_debug.last_rx_raw, 0, sizeof(g_ble_debug.last_rx_raw));
    memcpy(g_ble_debug.last_rx_raw, buf, raw_copy);

    /* 2. 生成可见 ASCII 预览串 (非打印字符以 '.' 替代，便于 Keil Watch 一眼阅读) */
    uint16_t asc_copy = (len < (sizeof(g_ble_debug.last_rx_ascii) - 1u))
                        ? len : (uint16_t)(sizeof(g_ble_debug.last_rx_ascii) - 1u);
    for (uint16_t i = 0u; i < asc_copy; i++) {
        uint8_t c = buf[i];
        g_ble_debug.last_rx_ascii[i] = (c >= 0x20u && c <= 0x7Eu) ? (char)c : '.';
    }
    g_ble_debug.last_rx_ascii[asc_copy] = '\0';

    /* 3. 旁路检测模块 AT: 应答行 (支持跨包拼接) */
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
            /* 收到二进制数据 (如 0xAA 0x55 协议帧)，清零文本行缓冲 */
            s_at_line_len = 0u;
        }
    }

    /* 4. 阶段 2.3 透传回显：非 AT 模块应答的数据原样回发给手机端验证全双工闭环 */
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

/* =============================================================================
 * 3. 对外公开 API 与 FreeRTOS 任务实现
 * ============================================================================= */

/**
 * @brief  初始化蓝牙应用模块、创建高优先级接收解析任务并绑定到底层 DMA 通知
 * @param  无
 * @retval 无
 */
void APP_BLE_Init(void)
{
    TaskHandle_t ble_task_handle = NULL;

    memset(&g_ble_debug, 0, sizeof(g_ble_debug));
    s_at_line_len = 0u;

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
    bool    boot_probed = false;

    for (;;) {
        /* 1. 等待系统上电稳定后，主动发一次 AT:VER? / AT:MAC? 自检模块握手 */
        if (!boot_probed && APP_Startup_IsReady()) {
            vTaskDelay(pdMS_TO_TICKS(150u)); /* 留足 HF-BL500 上电蓝牙栈初始化时间 */
            Ble_SendBootAtProbe();
            boot_probed = true;
        }

        /* 2. 响应 Keil Watch 手动重查 AT 命令 */
        if (g_ble_query_at_cmd != 0u) {
            g_ble_query_at_cmd = 0u;
            Ble_SendBootAtProbe();
        }

        /* 3. 等待 ISR 通知唤醒 (超时 100ms 兜底刷新统计与响应 Watch 命令) */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100u));

        /* 4. 从 SPSC 无锁环形缓冲一次性排空所有已到达字节 */
        uint16_t n = BSP_BLE_RingRead(rx_chunk, (uint16_t)sizeof(rx_chunk));
        while (n > 0u) {
            Ble_ConsumeChunk(rx_chunk, n);
            n = BSP_BLE_RingRead(rx_chunk, (uint16_t)sizeof(rx_chunk));
        }

        /* 5. 刷新底层统计快照供 Keil Watch 查看 */
        BSP_BLE_GetStats(&g_ble_debug.uart_stats);
    }
}
