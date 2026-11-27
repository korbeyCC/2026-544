/**
 * @file    mid_modbus_slave.c
 * @brief   通用 Modbus RTU 从站中间件实现 (多实例、DMA/IT 空闲断帧、原子 0x10、强 EMI 自愈)
 */

#include "mid_modbus_slave.h"
#include "task.h"
#include <string.h>

#define SLAVE_WATCHDOG_PERIOD_MS    50u     /**< 信号量等待超时巡检串口健康周期 (ms) */
#define SLAVE_TX_BLOCK_TIMEOUT_MS   20u     /**< DMA 忙或未配置 TX DMA 时的阻塞兜底超时 (ms) */

/* 多实例从站全局路由注册表 (按 huart 自动分发中断回调) */
static Modbus_Slave_t *s_slave_list[MID_MODBUS_SLAVE_MAX_INSTANCES] = { NULL };

/**
 * @brief  在注册表中按 huart 查找对应从站实例
 */
static Modbus_Slave_t *ModbusSlave_FindByUart(const UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return NULL;
    }
    for (uint8_t i = 0u; i < MID_MODBUS_SLAVE_MAX_INSTANCES; i++) {
        if (s_slave_list[i] != NULL && s_slave_list[i]->huart == huart) {
            return s_slave_list[i];
        }
    }
    return NULL;
}

/**
 * @brief  向注册表登记从站实例 (防重复登记)
 */
static bool ModbusSlave_RegisterInstance(Modbus_Slave_t *slave)
{
    for (uint8_t i = 0u; i < MID_MODBUS_SLAVE_MAX_INSTANCES; i++) {
        if (s_slave_list[i] == slave) {
            return true;
        }
    }
    for (uint8_t i = 0u; i < MID_MODBUS_SLAVE_MAX_INSTANCES; i++) {
        if (s_slave_list[i] == NULL) {
            s_slave_list[i] = slave;
            return true;
        }
    }
    return false;
}

/**
 * @brief  重新挂载底层 ReceiveToIdle 接收 (自动识别 DMA/IT 并禁能 DMA 半传输中断)
 */
static void ModbusSlave_ArmRx(Modbus_Slave_t *slave)
{
    if (slave == NULL || slave->huart == NULL) {
        return;
    }

    if (slave->use_dma_rx && slave->huart->hdmarx != NULL) {
        if (HAL_UARTEx_ReceiveToIdle_DMA(slave->huart, slave->dma_rx_buf,
                                         MID_MODBUS_SLAVE_BUF_SIZE) == HAL_OK) {
            /* 必须禁用 DMA 半传输中断，避免长报文到达缓冲区一半时触发假断帧 */
            __HAL_DMA_DISABLE_IT(slave->huart->hdmarx, DMA_IT_HT);
        }
    } else {
        (void)HAL_UARTEx_ReceiveToIdle_IT(slave->huart, slave->dma_rx_buf,
                                          MID_MODBUS_SLAVE_BUF_SIZE);
    }
}

/**
 * @brief  非阻塞发送应答帧 (优先 TX DMA，若未配置 TX DMA 或通道忙则短时阻塞兜底)
 */
static void ModbusSlave_Transmit(Modbus_Slave_t *slave, const uint8_t *data, uint16_t len)
{
    if (slave == NULL || slave->huart == NULL || data == NULL || len == 0u) {
        return;
    }

    if (slave->use_dma_tx && slave->huart->hdmatx != NULL) {
        if (HAL_UART_Transmit_DMA(slave->huart, (uint8_t *)data, len) == HAL_OK) {
            return;
        }
    }
    (void)HAL_UART_Transmit(slave->huart, (uint8_t *)data, len, SLAVE_TX_BLOCK_TIMEOUT_MS);
}

/**
 * @brief  发送标准 Modbus 异常应答帧
 */
static void ModbusSlave_SendException(Modbus_Slave_t *slave, uint8_t resp_addr,
                                      uint8_t func, uint8_t ex_code)
{
    slave->tx_frame[0] = resp_addr;
    slave->tx_frame[1] = (uint8_t)(func | 0x80u);
    slave->tx_frame[2] = ex_code;
    uint16_t crc       = MID_ModbusSlave_CRC16(slave->tx_frame, 3u);
    slave->tx_frame[3] = (uint8_t)(crc & 0xFFu);
    slave->tx_frame[4] = (uint8_t)((crc >> 8) & 0xFFu);
    ModbusSlave_Transmit(slave, slave->tx_frame, 5u);
}

/**
 * @brief  若存在挂起的新站号，在应答发出后立即生效并通知业务回调
 */
static void ModbusSlave_ApplyPendingAddr(Modbus_Slave_t *slave)
{
    if (slave->pending_addr != 0u) {
        slave->slave_addr   = slave->pending_addr;
        slave->pending_addr = 0u;
        if (slave->ops.on_addr_changed != NULL) {
            slave->ops.on_addr_changed(slave->slave_addr);
        }
    }
}

/* =============================================================================
 * 1. 硬件级抗干扰清错与看门狗自愈原语 (参考 2026-453 强 EMI 规范)
 * ============================================================================= */

void MID_ModbusSlave_CleanUartHardware(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->Instance == NULL) {
        return;
    }

    /* 1. 仅中止异常的接收链路，不干扰可能正在发送的 TX DMA */
    (void)HAL_UART_AbortReceive(huart);

    /* 2. 严格按 STM32F103 手册顺序先读 SR 再读 DR，彻底排空硬件残余脏字节 */
    volatile uint32_t tmpreg = huart->Instance->SR;
    tmpreg = huart->Instance->DR;
    (void)tmpreg;

    /* 3. 清除全部串口错误与空闲标志，并复位 HAL 句柄状态防 HAL_BUSY 永久死锁 */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_IDLEFLAG(huart);

    huart->ErrorCode = HAL_UART_ERROR_NONE;
    huart->RxState   = HAL_UART_STATE_READY;
}

bool MID_ModbusSlave_CheckAndHeal(Modbus_Slave_t *slave)
{
    if (slave == NULL || slave->huart == NULL || slave->huart->Instance == NULL) {
        return false;
    }

    UART_HandleTypeDef *huart  = slave->huart;
    uint32_t            sr     = huart->Instance->SR;
    bool                has_er = ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0u);
    bool                no_rx  = (huart->RxState != HAL_UART_STATE_BUSY_RX);
    bool                no_dma = (slave->use_dma_rx && huart->hdmarx != NULL &&
                                  ((huart->Instance->CR3 & USART_CR3_DMAR) == 0u));

    if (has_er || no_rx || no_dma) {
        slave->hw_err_count++;
        MID_ModbusSlave_CleanUartHardware(huart);
        ModbusSlave_ArmRx(slave);
        return true;
    }
    return false;
}

/* =============================================================================
 * 2. 标准功能码 0x03 / 0x06 / 0x10 协议引擎
 * ============================================================================= */

uint16_t MID_ModbusSlave_CRC16(const uint8_t *pData, uint16_t len)
{
    uint16_t crc = 0xFFFFu;

    for (uint16_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)pData[i];
        for (uint8_t j = 0u; j < 8u; j++) {
            if ((crc & 0x0001u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static void ModbusSlave_Handle03(Modbus_Slave_t *slave, const uint8_t *req, uint16_t len)
{
    uint8_t resp_addr = slave->slave_addr;

    if (len != 8u || slave->ops.read_reg == NULL) {
        ModbusSlave_SendException(slave, resp_addr, 0x03u, MODBUS_SLAVE_EX_ILLEGAL_VAL);
        return;
    }

    uint16_t start_reg = ((uint16_t)req[2] << 8) | req[3];
    uint16_t qty       = ((uint16_t)req[4] << 8) | req[5];

    if (qty == 0u || qty > MID_MODBUS_SLAVE_MAX_REGS ||
        (uint16_t)(5u + qty * 2u) > MID_MODBUS_SLAVE_BUF_SIZE) {
        ModbusSlave_SendException(slave, resp_addr, 0x03u, MODBUS_SLAVE_EX_ILLEGAL_VAL);
        return;
    }

    uint8_t byte_count = (uint8_t)(qty * 2u);
    slave->tx_frame[0] = resp_addr;
    slave->tx_frame[1] = 0x03u;
    slave->tx_frame[2] = byte_count;

    for (uint16_t i = 0u; i < qty; i++) {
        uint16_t reg_val = 0u;
        if (!slave->ops.read_reg((uint16_t)(start_reg + i), &reg_val)) {
            ModbusSlave_SendException(slave, resp_addr, 0x03u, MODBUS_SLAVE_EX_ILLEGAL_ADDR);
            return;
        }
        slave->tx_frame[3u + i * 2u]      = (uint8_t)((reg_val >> 8) & 0xFFu);
        slave->tx_frame[3u + i * 2u + 1u] = (uint8_t)(reg_val & 0xFFu);
    }

    uint16_t tx_len        = (uint16_t)(3u + byte_count);
    uint16_t crc           = MID_ModbusSlave_CRC16(slave->tx_frame, tx_len);
    slave->tx_frame[tx_len++] = (uint8_t)(crc & 0xFFu);
    slave->tx_frame[tx_len++] = (uint8_t)((crc >> 8) & 0xFFu);

    ModbusSlave_Transmit(slave, slave->tx_frame, tx_len);
}

static void ModbusSlave_Handle06(Modbus_Slave_t *slave, const uint8_t *req,
                                 uint16_t len, bool is_broadcast)
{
    uint8_t resp_addr = slave->slave_addr;
    uint8_t ex_code   = MODBUS_SLAVE_EX_ILLEGAL_VAL;

    if (len != 8u || slave->ops.write_reg == NULL) {
        if (!is_broadcast) {
            ModbusSlave_SendException(slave, resp_addr, 0x06u, MODBUS_SLAVE_EX_ILLEGAL_VAL);
        }
        return;
    }

    uint16_t reg_addr = ((uint16_t)req[2] << 8) | req[3];
    uint16_t reg_val  = ((uint16_t)req[4] << 8) | req[5];

    if (slave->ops.validate_write != NULL &&
        !slave->ops.validate_write(reg_addr, reg_val, &ex_code)) {
        if (!is_broadcast) {
            ModbusSlave_SendException(slave, resp_addr, 0x06u, ex_code);
        }
        return;
    }

    if (!slave->ops.write_reg(reg_addr, reg_val, 0x06u, &ex_code)) {
        slave->pending_addr = 0u;
        if (!is_broadcast) {
            ModbusSlave_SendException(slave, resp_addr, 0x06u, ex_code);
        }
        return;
    }

    if (!is_broadcast) {
        memcpy(slave->tx_frame, req, 8u);
        ModbusSlave_Transmit(slave, slave->tx_frame, 8u);
    }
    ModbusSlave_ApplyPendingAddr(slave);
}

static void ModbusSlave_Handle10(Modbus_Slave_t *slave, const uint8_t *req,
                                 uint16_t len, bool is_broadcast)
{
    uint8_t resp_addr = slave->slave_addr;
    uint8_t ex_code   = MODBUS_SLAVE_EX_ILLEGAL_VAL;

    if (len < 9u || slave->ops.write_reg == NULL) {
        if (!is_broadcast) {
            ModbusSlave_SendException(slave, resp_addr, 0x10u, MODBUS_SLAVE_EX_ILLEGAL_VAL);
        }
        return;
    }

    uint16_t start_reg  = ((uint16_t)req[2] << 8) | req[3];
    uint16_t qty        = ((uint16_t)req[4] << 8) | req[5];
    uint8_t  byte_count = req[6];

    if (qty == 0u || qty > MID_MODBUS_SLAVE_MAX_REGS ||
        byte_count != (uint8_t)(qty * 2u) || len != (uint16_t)(9u + byte_count)) {
        if (!is_broadcast) {
            ModbusSlave_SendException(slave, resp_addr, 0x10u, MODBUS_SLAVE_EX_ILLEGAL_VAL);
        }
        return;
    }

    /* 整批原子预校验：任一寄存器地址或数值不合法则整帧拒写，绝不产生半写入 */
    if (slave->ops.validate_write != NULL) {
        for (uint16_t i = 0u; i < qty; i++) {
            uint16_t reg_val = ((uint16_t)req[7u + i * 2u] << 8) | req[8u + i * 2u];
            if (!slave->ops.validate_write((uint16_t)(start_reg + i), reg_val, &ex_code)) {
                if (!is_broadcast) {
                    ModbusSlave_SendException(slave, resp_addr, 0x10u, ex_code);
                }
                return;
            }
        }
    }

    for (uint16_t i = 0u; i < qty; i++) {
        uint16_t reg_val = ((uint16_t)req[7u + i * 2u] << 8) | req[8u + i * 2u];
        if (!slave->ops.write_reg((uint16_t)(start_reg + i), reg_val, 0x10u, &ex_code)) {
            slave->pending_addr = 0u;
            if (!is_broadcast) {
                ModbusSlave_SendException(slave, resp_addr, 0x10u, ex_code);
            }
            return;
        }
    }

    if (!is_broadcast) {
        slave->tx_frame[0] = resp_addr;
        slave->tx_frame[1] = 0x10u;
        slave->tx_frame[2] = req[2];
        slave->tx_frame[3] = req[3];
        slave->tx_frame[4] = req[4];
        slave->tx_frame[5] = req[5];
        uint16_t crc       = MID_ModbusSlave_CRC16(slave->tx_frame, 6u);
        slave->tx_frame[6] = (uint8_t)(crc & 0xFFu);
        slave->tx_frame[7] = (uint8_t)((crc >> 8) & 0xFFu);
        ModbusSlave_Transmit(slave, slave->tx_frame, 8u);
    }
    ModbusSlave_ApplyPendingAddr(slave);
}

/* =============================================================================
 * 3. 对外初始化、帧处理、任务自举与中断桥接接口
 * ============================================================================= */

bool MID_ModbusSlave_Init(Modbus_Slave_t *slave, UART_HandleTypeDef *huart,
                          uint8_t slave_addr, const Modbus_Slave_Ops_t *ops)
{
    if (slave == NULL || huart == NULL || ops == NULL) {
        return false;
    }

    memset(slave, 0, sizeof(Modbus_Slave_t));
    slave->huart      = huart;
    slave->slave_addr = (slave_addr >= 1u && slave_addr <= 247u) ? slave_addr : 1u;
    slave->use_dma_rx = (huart->hdmarx != NULL);
    slave->use_dma_tx = (huart->hdmatx != NULL);
    slave->ops        = *ops;
    slave->rx_sem     = xSemaphoreCreateBinary();

    if (slave->rx_sem == NULL || !ModbusSlave_RegisterInstance(slave)) {
        return false;
    }

    MID_ModbusSlave_CleanUartHardware(huart);
    ModbusSlave_ArmRx(slave);
    return true;
}

static void ModbusSlave_WorkerTask(void *pvParameters)
{
    Modbus_Slave_t *slave = (Modbus_Slave_t *)pvParameters;

    for (;;) {
        if (xSemaphoreTake(slave->rx_sem, pdMS_TO_TICKS(SLAVE_WATCHDOG_PERIOD_MS)) == pdTRUE) {
            uint16_t frame_len;
            taskENTER_CRITICAL();
            frame_len = slave->isr_rx_len;
            if (frame_len > MID_MODBUS_SLAVE_BUF_SIZE) {
                frame_len = MID_MODBUS_SLAVE_BUF_SIZE;
            }
            memcpy(slave->rx_frame, slave->isr_rx_buf, frame_len);
            slave->isr_rx_len = 0u;
            taskEXIT_CRITICAL();

            (void)MID_ModbusSlave_ProcessFrame(slave, slave->rx_frame, frame_len);
        } else {
            /* 每 50ms 空闲巡检一次串口健康，防止强 EMI 导致 DMA 静默假死 */
            (void)MID_ModbusSlave_CheckAndHeal(slave);
        }
    }
}

bool MID_ModbusSlave_StartTask(Modbus_Slave_t *slave, const char *task_name,
                               uint16_t stack_word, UBaseType_t priority)
{
    if (slave == NULL || slave->rx_sem == NULL) {
        return false;
    }
    const char *name = (task_name != NULL) ? task_name : "MB_Slave";
    return (xTaskCreate(ModbusSlave_WorkerTask, name, stack_word, slave, priority, NULL) == pdPASS);
}

void MID_ModbusSlave_DeferAddressChange(Modbus_Slave_t *slave, uint8_t new_addr)
{
    if (slave != NULL && new_addr >= 1u && new_addr <= 247u) {
        slave->pending_addr = new_addr;
    }
}

void MID_ModbusSlave_SetAddress(Modbus_Slave_t *slave, uint8_t slave_addr)
{
    if (slave != NULL && slave_addr >= 1u && slave_addr <= 247u) {
        slave->slave_addr = slave_addr;
    }
}

uint8_t MID_ModbusSlave_GetAddress(const Modbus_Slave_t *slave)
{
    return (slave != NULL) ? slave->slave_addr : 0u;
}

bool MID_ModbusSlave_ProcessFrame(Modbus_Slave_t *slave, const uint8_t *frame, uint16_t len)
{
    if (slave == NULL || frame == NULL || len < 4u) {
        return false;
    }

    bool is_broadcast = (frame[0] == 0x00u);
    if (frame[0] != slave->slave_addr && !is_broadcast) {
        return false;
    }

    uint16_t calc_crc = MID_ModbusSlave_CRC16(frame, (uint16_t)(len - 2u));
    uint16_t recv_crc = ((uint16_t)frame[len - 1u] << 8) | frame[len - 2u];
    if (calc_crc != recv_crc) {
        return false;
    }

    slave->rx_frame_count++;

    switch (frame[1]) {
        case 0x03u:
            if (!is_broadcast) {
                ModbusSlave_Handle03(slave, frame, len);
            }
            break;

        case 0x06u:
            ModbusSlave_Handle06(slave, frame, len, is_broadcast);
            break;

        case 0x10u:
            ModbusSlave_Handle10(slave, frame, len, is_broadcast);
            break;

        default:
            if (!is_broadcast) {
                ModbusSlave_SendException(slave, slave->slave_addr, frame[1],
                                          MODBUS_SLAVE_EX_ILLEGAL_FUNC);
            }
            break;
    }

    return true;
}

bool MID_ModbusSlave_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    Modbus_Slave_t *slave = ModbusSlave_FindByUart(huart);
    if (slave == NULL) {
        return false;
    }

    if (size > 0u) {
        uint16_t copy_len = (size > MID_MODBUS_SLAVE_BUF_SIZE) ? MID_MODBUS_SLAVE_BUF_SIZE : size;
        memcpy(slave->isr_rx_buf, slave->dma_rx_buf, copy_len);
        slave->isr_rx_len = copy_len;

        if (slave->rx_sem != NULL) {
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            (void)xSemaphoreGiveFromISR(slave->rx_sem, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }

    /* 立刻重新挂载下一次空闲断帧监听 */
    ModbusSlave_ArmRx(slave);
    return true;
}

bool MID_ModbusSlave_OnError(UART_HandleTypeDef *huart)
{
    Modbus_Slave_t *slave = ModbusSlave_FindByUart(huart);
    if (slave == NULL) {
        return false;
    }

    slave->hw_err_count++;
    MID_ModbusSlave_CleanUartHardware(huart);
    ModbusSlave_ArmRx(slave);
    return true;
}
