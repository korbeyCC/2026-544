/**
 * @file    mid_modbus.c
 * @brief   Modbus RTU 主站中间件实现 (DMA/IT 空闲中断接收 + 强 EMI 抗干扰 + 硬件错误自愈)
 */

#include "mid_modbus.h"
#include <string.h>

/* =============================================================================
 * 1. 内部常量与多实例路由注册表
 * ============================================================================= */
#define MODBUS_TIMEOUT_MS         30u
#define MODBUS_TX_TIMEOUT_MS      50u
#define MODBUS_TC_WAIT_GUARD      100000u

#define MB_FUNC_READ_HOLDING_REGS 0x03u
#define MB_FUNC_WRITE_SINGLE_REG  0x06u
#define MB_FUNC_WRITE_MULTI_REGS  0x10u

/* 内部已注册主站指针表 (用于 HAL 中断回调按 huart 自动路由，零硬编码串口数量) */
static Modbus_Master_t *s_master_registry[MID_MODBUS_MAX_INSTANCES];

/* =============================================================================
 * 2. 内部辅助函数：实例注册、硬件清理、按需挂载接收与波特率无损切换
 * ============================================================================= */

/**
 * @brief  将主站实例注册到内部回调路由表 (支持重复初始化原地去重)
 */
static void register_master_instance(Modbus_Master_t *master)
{
    int free_slot = -1;

    for (uint32_t i = 0; i < MID_MODBUS_MAX_INSTANCES; i++) {
        if (s_master_registry[i] == master ||
            (s_master_registry[i] != NULL && s_master_registry[i]->huart == master->huart)) {
            s_master_registry[i] = master;
            return;
        }
        if (free_slot < 0 && s_master_registry[i] == NULL) {
            free_slot = (int)i;
        }
    }

    if (free_slot >= 0) {
        s_master_registry[free_slot] = master;
    }
}

/**
 * @brief  按串口句柄查找已注册的 Modbus 主站实例
 */
static Modbus_Master_t *find_master_by_huart(const UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return NULL;
    }
    for (uint32_t i = 0; i < MID_MODBUS_MAX_INSTANCES; i++) {
        if (s_master_registry[i] != NULL && s_master_registry[i]->huart == huart) {
            return s_master_registry[i];
        }
    }
    return NULL;
}

/**
 * @brief  重置主站接收缓冲区与控制标志位
 */
static inline void reset_master_rx(Modbus_Master_t *master)
{
    if (master == NULL) {
        return;
    }
    memset(master->rx_buf, 0, sizeof(master->rx_buf));
    master->rx_count    = 0;
    master->rx_complete = 0;
    master->rx_error    = 0;
    master->timeout_cnt = 0;
}

/**
 * @brief  启动串口空闲中断接收 (优先 DMA 并关闭半传输中断，无 DMA 时自动降级至 IT 空闲接收)
 */
static void arm_uart_rx(UART_HandleTypeDef *huart, uint8_t *rx_buf, uint16_t rx_buf_size, bool use_dma)
{
    if (huart == NULL || rx_buf == NULL || rx_buf_size == 0u) {
        return;
    }

    if (use_dma && huart->hdmarx != NULL) {
        if (HAL_UARTEx_ReceiveToIdle_DMA(huart, rx_buf, rx_buf_size) == HAL_OK) {
            /* 关闭 DMA 半传输中断，杜绝长报文达到缓冲区一半时误触发 RxEventCallback 截断帧 */
            __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        }
    } else {
        (void)HAL_UARTEx_ReceiveToIdle_IT(huart, rx_buf, rx_buf_size);
    }
}

/**
 * @brief  等待物理移位寄存器 TC (Transmission Complete) 置位 (带超时保护防硬件异常死等)
 */
static void wait_uart_tx_complete(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->Instance == NULL) {
        return;
    }
    uint32_t guard = MODBUS_TC_WAIT_GUARD;
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TC) == RESET && guard-- > 0u) {
    }
}

/**
 * @brief  仅重配波特率寄存器，不拆 MSP/DMA/NVIC 句柄关联
 */
static void apply_uart_baud(UART_HandleTypeDef *huart, uint32_t baudrate)
{
    if (huart == NULL) {
        return;
    }
    HAL_UART_AbortReceive(huart);
    huart->Init.BaudRate = baudrate;
    /* gState 非 RESET 时 HAL_UART_Init 仅重配寄存器，不会重新执行 MspDeInit/MspInit */
    (void)HAL_UART_Init(huart);
}

/**
 * @brief  校验并解析标准读保持寄存器 (0x03) 响应帧
 */
static bool parse_read_response(Modbus_Master_t *master)
{
    uint16_t expected_len = (uint16_t)(5u + master->expected_reg_cnt * 2u);

    if (master->rx_count < expected_len) {
        return false;
    }
    if (master->rx_buf[0] != master->slave_addr) {
        return false;
    }
    if (master->rx_buf[1] != MB_FUNC_READ_HOLDING_REGS) {
        if (master->rx_buf[1] == (uint8_t)(MB_FUNC_READ_HOLDING_REGS | 0x80u) && master->rx_count >= 5u) {
            uint16_t ex_crc_calc = MID_Modbus_CRC16(master->rx_buf, 3u);
            uint16_t ex_crc_recv = (uint16_t)master->rx_buf[3] | ((uint16_t)master->rx_buf[4] << 8);
            if (ex_crc_calc == ex_crc_recv) {
                master->last_ex_code = master->rx_buf[2];
            }
        }
        return false;
    }
    if (master->rx_buf[2] != (uint8_t)(master->expected_reg_cnt * 2u)) {
        return false;
    }

    uint16_t crc_calc = MID_Modbus_CRC16(master->rx_buf, (uint16_t)(expected_len - 2u));
    uint16_t crc_recv = (uint16_t)master->rx_buf[expected_len - 2u] |
                        ((uint16_t)master->rx_buf[expected_len - 1u] << 8);
    if (crc_calc != crc_recv) {
        return false;
    }

    for (uint16_t i = 0; i < master->expected_reg_cnt; i++) {
        master->temp_buf[i] = ((uint16_t)master->rx_buf[3u + i * 2u] << 8) | master->rx_buf[4u + i * 2u];
    }
    return true;
}

/**
 * @brief  校验写应答 (0x06 / 0x10) 或异常应答 (0x86 / 0x90)
 */
static bool parse_write_response(Modbus_Master_t *master)
{
    uint8_t expected_func = master->tx_buf[1];

    if (master->rx_count >= 8u &&
        master->rx_buf[0] == master->slave_addr &&
        master->rx_buf[1] == expected_func) {
        uint16_t crc_calc = MID_Modbus_CRC16(master->rx_buf, 6u);
        uint16_t crc_recv = (uint16_t)master->rx_buf[6] | ((uint16_t)master->rx_buf[7] << 8);
        if (crc_calc == crc_recv) {
            return true;
        }
    } else if (master->rx_count >= 5u &&
               master->rx_buf[0] == master->slave_addr &&
               master->rx_buf[1] == (uint8_t)(expected_func | 0x80u)) {
        uint16_t crc_calc = MID_Modbus_CRC16(master->rx_buf, 3u);
        uint16_t crc_recv = (uint16_t)master->rx_buf[3] | ((uint16_t)master->rx_buf[4] << 8);
        if (crc_calc == crc_recv) {
            master->last_ex_code = master->rx_buf[2];
        }
    }

    return false;
}

/* =============================================================================
 * 3. 公开底层抗干扰与自愈原语
 * ============================================================================= */

void MID_Modbus_CleanUartHardware(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->Instance == NULL) {
        return;
    }

    /* 1. 安全中止当前接收链路 (兼容 DMA 与 IT 空闲接收，不干扰正在进行的发送) */
    (void)HAL_UART_AbortReceive(huart);

    /* 2. 严格遵循 STM32F103 参考手册：按序先读 SR 再读 DR，
     *    彻底清除 ORE/NE/FE/PE 标志并排空移位/数据寄存器中残存的脏字节 */
    volatile uint32_t dummy_sr = huart->Instance->SR;
    volatile uint32_t dummy_dr = huart->Instance->DR;
    (void)dummy_sr;
    (void)dummy_dr;

    /* 3. 清空 HAL 库所有错误与空闲标志 */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_IDLEFLAG(huart);

    /* 4. 强制复位 HAL 句柄状态，确保后续 ReceiveToIdle_DMA/IT 绝不被 HAL_BUSY 拒绝 */
    huart->ErrorCode     = HAL_UART_ERROR_NONE;
    huart->RxState       = HAL_UART_STATE_READY;
    huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
}

bool MID_Modbus_CheckAndHealUart(UART_HandleTypeDef *huart, uint8_t *rx_buf, uint16_t rx_buf_size)
{
    if (huart == NULL || huart->Instance == NULL || rx_buf == NULL || rx_buf_size == 0u) {
        return false;
    }

    uint32_t sr = READ_REG(huart->Instance->SR);

    /* 条件 1: 硬件错误标志挂起 (ORE/NE/FE/PE) */
    bool has_err = (sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0u;

    /* 条件 2: HAL 接收状态脱离 BUSY_RX (如被 HAL 错误流异常中止) */
    bool not_receiving = (huart->RxState != HAL_UART_STATE_BUSY_RX);

    /* 条件 3: 绑定了 RX DMA 但 CR3 的 DMAR 使能位丢失 */
    bool dmar_disabled = (huart->hdmarx != NULL) && ((huart->Instance->CR3 & USART_CR3_DMAR) == 0u);

    if (has_err || not_receiving || dmar_disabled) {
        MID_Modbus_CleanUartHardware(huart);
        memset(rx_buf, 0, rx_buf_size);
        arm_uart_rx(huart, rx_buf, rx_buf_size, (huart->hdmarx != NULL));
        return true;
    }

    return false;
}

/* =============================================================================
 * 4. HAL 中断回调转发接口 (中断打标，任务层延迟结算)
 * ============================================================================= */

bool MID_Modbus_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    Modbus_Master_t *master = find_master_by_huart(huart);
    if (master == NULL) {
        return false;
    }

    if (size > sizeof(master->rx_buf)) {
        size = (uint16_t)sizeof(master->rx_buf);
    }

    master->rx_count    = size;
    master->rx_complete = 1u;

    /* 本次应答已收齐：绝不在此处重挂 DMA，防止空闲总线杂波持续触发中断重入，
     * 统一在下一帧指令发送完毕后按需重新挂载接收。 */
    return true;
}

bool MID_Modbus_OnError(UART_HandleTypeDef *huart)
{
    Modbus_Master_t *master = find_master_by_huart(huart);
    if (master == NULL) {
        return false;
    }

    /* 1. 硬件级彻底清除 ORE/NE/FE/PE 与残余脏数据，杜绝串口假死锁死 */
    MID_Modbus_CleanUartHardware(huart);

    /* 2. 【核心架构规范】：中断内仅打上 rx_error 标记并累计统计，
     *    绝不在中断内粗暴修改 state 或丢弃回调，状态流转统一交由 1ms 任务层安全结算 */
    master->rx_error    = 1u;
    master->rx_complete = 0u;
    master->rx_count    = 0u;
    master->hw_err_count++;
    return true;
}

/* =============================================================================
 * 5. CRC16、初始化与 Modbus RTU 业务收发接口
 * ============================================================================= */

uint16_t MID_Modbus_CRC16(const uint8_t *pData, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)pData[pos];
        for (uint8_t i = 8u; i != 0u; i--) {
            if ((crc & 0x0001u) != 0u) {
                crc >>= 1;
                crc ^= 0xA001u;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

void MID_Modbus_InitMaster(Modbus_Master_t *master, UART_HandleTypeDef *huart, uint8_t slave_addr)
{
    if (master == NULL) {
        return;
    }

    memset(master, 0, sizeof(Modbus_Master_t));
    master->huart      = huart;
    master->slave_addr = slave_addr;
    master->state      = MODBUS_STATE_IDLE;
    master->use_dma_rx = (huart != NULL && huart->hdmarx != NULL);

    if (huart != NULL) {
        register_master_instance(master);
        /* 初始化时硬件级清空错误标志并停用闲置 DMA，待发送指令时按需拉起接收 */
        MID_Modbus_CleanUartHardware(huart);
        reset_master_rx(master);
    }
}

void MID_Modbus_SetMasterBaudRate(Modbus_Master_t *master, uint32_t baudrate)
{
    if (master == NULL || master->huart == NULL) {
        return;
    }

    apply_uart_baud(master->huart, baudrate);
    MID_Modbus_CleanUartHardware(master->huart);
    reset_master_rx(master);
    master->last_ex_code = 0;
    master->state        = MODBUS_STATE_IDLE;
    master->read_cb      = NULL;
    master->write_cb     = NULL;
}

void MID_Modbus_WriteSingleRegNoWait(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value)
{
    if (master == NULL || master->huart == NULL) {
        return;
    }

    MID_Modbus_CleanUartHardware(master->huart);
    reset_master_rx(master);
    master->last_ex_code = 0;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = MB_FUNC_WRITE_SINGLE_REG;
    master->tx_buf[2] = (uint8_t)(reg_addr >> 8);
    master->tx_buf[3] = (uint8_t)(reg_addr & 0xFFu);
    master->tx_buf[4] = (uint8_t)(value >> 8);
    master->tx_buf[5] = (uint8_t)(value & 0xFFu);

    uint16_t crc      = MID_Modbus_CRC16(master->tx_buf, 6u);
    master->tx_buf[6] = (uint8_t)(crc & 0xFFu);
    master->tx_buf[7] = (uint8_t)(crc >> 8);

    __HAL_UART_CLEAR_FLAG(master->huart, UART_FLAG_TC);
    (void)HAL_UART_Transmit(master->huart, master->tx_buf, 8u, MODBUS_TX_TIMEOUT_MS);
    wait_uart_tx_complete(master->huart);
    master->state = MODBUS_STATE_IDLE;
}

bool MID_Modbus_WriteSingleReg(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value, modbus_write_callback_t callback)
{
    if (master == NULL || master->huart == NULL || master->state != MODBUS_STATE_IDLE) {
        return false;
    }

    /* 发送前硬件级清理错误标志与残余脏数据，杜绝 HAL_BUSY 与脏字节拼接 */
    MID_Modbus_CleanUartHardware(master->huart);
    reset_master_rx(master);

    master->write_cb     = callback;
    master->last_ex_code = 0;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = MB_FUNC_WRITE_SINGLE_REG;
    master->tx_buf[2] = (uint8_t)(reg_addr >> 8);
    master->tx_buf[3] = (uint8_t)(reg_addr & 0xFFu);
    master->tx_buf[4] = (uint8_t)(value >> 8);
    master->tx_buf[5] = (uint8_t)(value & 0xFFu);

    uint16_t crc      = MID_Modbus_CRC16(master->tx_buf, 6u);
    master->tx_buf[6] = (uint8_t)(crc & 0xFFu);
    master->tx_buf[7] = (uint8_t)(crc >> 8);

    master->state = MODBUS_STATE_WAIT_WRITE_RESP;

    __HAL_UART_CLEAR_FLAG(master->huart, UART_FLAG_TC);
    (void)HAL_UART_Transmit(master->huart, master->tx_buf, 8u, MODBUS_TX_TIMEOUT_MS);

    /* 发送完毕立刻按需挂载 DMA/IT 接收监听本次应答 */
    arm_uart_rx(master->huart, master->rx_buf, (uint16_t)sizeof(master->rx_buf), master->use_dma_rx);
    return true;
}

bool MID_Modbus_WriteSingleRegThenSwitchBaud(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value, uint32_t baudrate, modbus_write_callback_t callback)
{
    if (master == NULL || master->huart == NULL || master->state != MODBUS_STATE_IDLE) {
        return false;
    }

    /* 1. 按当前波特率清理并发送切波特率写寄存器指令 */
    MID_Modbus_CleanUartHardware(master->huart);
    reset_master_rx(master);

    master->write_cb     = callback;
    master->last_ex_code = 0;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = MB_FUNC_WRITE_SINGLE_REG;
    master->tx_buf[2] = (uint8_t)(reg_addr >> 8);
    master->tx_buf[3] = (uint8_t)(reg_addr & 0xFFu);
    master->tx_buf[4] = (uint8_t)(value >> 8);
    master->tx_buf[5] = (uint8_t)(value & 0xFFu);

    uint16_t crc      = MID_Modbus_CRC16(master->tx_buf, 6u);
    master->tx_buf[6] = (uint8_t)(crc & 0xFFu);
    master->tx_buf[7] = (uint8_t)(crc >> 8);

    __HAL_UART_CLEAR_FLAG(master->huart, UART_FLAG_TC);
    (void)HAL_UART_Transmit(master->huart, master->tx_buf, 8u, MODBUS_TX_TIMEOUT_MS);

    /* 2. 严格等待物理移位寄存器全部吐完 (TC 置位)，避免中途切波特率截断报文 */
    wait_uart_tx_complete(master->huart);

    /* 3. 立刻切换本地波特率，清空毛刺并挂载接收监听新波特率回包 */
    apply_uart_baud(master->huart, baudrate);
    MID_Modbus_CleanUartHardware(master->huart);
    reset_master_rx(master);

    master->state = MODBUS_STATE_WAIT_WRITE_RESP;
    arm_uart_rx(master->huart, master->rx_buf, (uint16_t)sizeof(master->rx_buf), master->use_dma_rx);
    return true;
}

bool MID_Modbus_ReadRegs(Modbus_Master_t *master, uint16_t start_addr, uint16_t reg_count, modbus_read_callback_t callback)
{
    /* 64 字节 rx_buf 最大容纳 5 + 29*2 = 63 字节响应 */
    if (master == NULL || master->huart == NULL || master->state != MODBUS_STATE_IDLE ||
        reg_count == 0u || reg_count > 29u) {
        return false;
    }

    MID_Modbus_CleanUartHardware(master->huart);
    reset_master_rx(master);

    master->read_cb          = callback;
    master->last_ex_code     = 0;
    master->expected_reg_cnt = reg_count;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = MB_FUNC_READ_HOLDING_REGS;
    master->tx_buf[2] = (uint8_t)(start_addr >> 8);
    master->tx_buf[3] = (uint8_t)(start_addr & 0xFFu);
    master->tx_buf[4] = (uint8_t)(reg_count >> 8);
    master->tx_buf[5] = (uint8_t)(reg_count & 0xFFu);

    uint16_t crc      = MID_Modbus_CRC16(master->tx_buf, 6u);
    master->tx_buf[6] = (uint8_t)(crc & 0xFFu);
    master->tx_buf[7] = (uint8_t)(crc >> 8);

    master->state = MODBUS_STATE_WAIT_READ_RESP;

    __HAL_UART_CLEAR_FLAG(master->huart, UART_FLAG_TC);
    (void)HAL_UART_Transmit(master->huart, master->tx_buf, 8u, MODBUS_TX_TIMEOUT_MS);

    arm_uart_rx(master->huart, master->rx_buf, (uint16_t)sizeof(master->rx_buf), master->use_dma_rx);
    return true;
}

bool MID_Modbus_WriteMultipleRegs(Modbus_Master_t *master, uint16_t start_addr, uint16_t reg_count, const uint16_t *data, modbus_write_callback_t callback)
{
    if (master == NULL || master->huart == NULL || master->state != MODBUS_STATE_IDLE ||
        reg_count == 0u || reg_count > 20u || data == NULL) {
        return false;
    }

    MID_Modbus_CleanUartHardware(master->huart);
    reset_master_rx(master);

    master->write_cb     = callback;
    master->last_ex_code = 0;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = MB_FUNC_WRITE_MULTI_REGS;
    master->tx_buf[2] = (uint8_t)(start_addr >> 8);
    master->tx_buf[3] = (uint8_t)(start_addr & 0xFFu);
    master->tx_buf[4] = (uint8_t)(reg_count >> 8);
    master->tx_buf[5] = (uint8_t)(reg_count & 0xFFu);
    master->tx_buf[6] = (uint8_t)(reg_count * 2u);

    uint16_t idx = 7u;
    for (uint16_t i = 0; i < reg_count; i++) {
        master->tx_buf[idx++] = (uint8_t)(data[i] >> 8);
        master->tx_buf[idx++] = (uint8_t)(data[i] & 0xFFu);
    }

    uint16_t crc          = MID_Modbus_CRC16(master->tx_buf, idx);
    master->tx_buf[idx++] = (uint8_t)(crc & 0xFFu);
    master->tx_buf[idx++] = (uint8_t)(crc >> 8);

    master->state = MODBUS_STATE_WAIT_WRITE_RESP;

    __HAL_UART_CLEAR_FLAG(master->huart, UART_FLAG_TC);
    (void)HAL_UART_Transmit(master->huart, master->tx_buf, idx, MODBUS_TX_TIMEOUT_MS);

    arm_uart_rx(master->huart, master->rx_buf, (uint16_t)sizeof(master->rx_buf), master->use_dma_rx);
    return true;
}

/* =============================================================================
 * 6. 1ms 周期任务层延迟结算状态机
 * ============================================================================= */

void MID_Modbus_Process_1ms(Modbus_Master_t *master)
{
    if (master == NULL) {
        return;
    }

    switch (master->state) {
        case MODBUS_STATE_IDLE:
            /* 空闲态下偶发的总线杂波错误标记，直接安全清理 */
            if (master->rx_error) {
                master->rx_error = 0u;
            }
            break;

        case MODBUS_STATE_WAIT_READ_RESP:
            /* 1. 硬件通信错误响应 (ORE/NE/FE/PE)，毫秒级主动上报失败，无需盲等 30ms 超时 */
            if (master->rx_error) {
                master->rx_error    = 0u;
                master->rx_complete = 0u;
                master->state       = MODBUS_STATE_IDLE;
                if (master->read_cb != NULL) {
                    modbus_read_callback_t cb = master->read_cb;
                    master->read_cb           = NULL;
                    cb(NULL, 0u);
                }
                break;
            }

            /* 2. 正常接收完成解析 */
            if (master->rx_complete) {
                master->rx_complete = 0u;
                bool success        = parse_read_response(master);
                master->state       = MODBUS_STATE_IDLE;
                if (master->read_cb != NULL) {
                    modbus_read_callback_t cb = master->read_cb;
                    master->read_cb           = NULL;
                    cb(success ? master->temp_buf : NULL, success ? 1u : 0u);
                }
                break;
            }

            /* 3. 超时管理：超时强制清理挂起的 DMA，防止迟到回包污染下一帧 */
            master->timeout_cnt++;
            if (master->timeout_cnt >= MODBUS_TIMEOUT_MS) {
                MID_Modbus_CleanUartHardware(master->huart);
                master->rx_complete = 0u;
                master->state       = MODBUS_STATE_IDLE;
                if (master->read_cb != NULL) {
                    modbus_read_callback_t cb = master->read_cb;
                    master->read_cb           = NULL;
                    cb(NULL, 0u);
                }
            }
            break;

        case MODBUS_STATE_WAIT_WRITE_RESP:
            /* 1. 硬件通信错误响应 (ORE/NE/FE/PE)，毫秒级快速失败触发上层重试 */
            if (master->rx_error) {
                master->rx_error     = 0u;
                master->rx_complete  = 0u;
                master->last_ex_code = 0u;
                master->state        = MODBUS_STATE_IDLE;
                if (master->write_cb != NULL) {
                    modbus_write_callback_t cb = master->write_cb;
                    master->write_cb           = NULL;
                    cb(0u);
                }
                break;
            }

            /* 2. 正常接收完成解析 */
            if (master->rx_complete) {
                master->rx_complete  = 0u;
                master->last_ex_code = 0u;
                bool success         = parse_write_response(master);
                master->state        = MODBUS_STATE_IDLE;
                if (master->write_cb != NULL) {
                    modbus_write_callback_t cb = master->write_cb;
                    master->write_cb           = NULL;
                    cb(success ? 1u : 0u);
                }
                break;
            }

            /* 3. 超时管理：超时强制清理挂起的 DMA */
            master->timeout_cnt++;
            if (master->timeout_cnt >= MODBUS_TIMEOUT_MS) {
                MID_Modbus_CleanUartHardware(master->huart);
                master->rx_complete  = 0u;
                master->last_ex_code = 0u;
                master->state        = MODBUS_STATE_IDLE;
                if (master->write_cb != NULL) {
                    modbus_write_callback_t cb = master->write_cb;
                    master->write_cb           = NULL;
                    cb(0u);
                }
            }
            break;

        default:
            master->state = MODBUS_STATE_IDLE;
            break;
    }
}
