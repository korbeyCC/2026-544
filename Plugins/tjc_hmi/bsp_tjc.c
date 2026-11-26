/**
 * @file    bsp_tjc.c
 * @brief   陶晶驰 (TJC) 串口屏板级支持包 (BSP) 源文件
 */

#include "bsp_tjc.h"

static UART_HandleTypeDef huart_tjc;

/* 接收环形缓冲区管理变量 */
static volatile uint8_t  s_rx_buf[TJC_RX_RING_BUF_SIZE];
static volatile uint16_t s_rx_head = 0;
static volatile uint16_t s_rx_tail = 0;

void BSP_TJC_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    s_rx_head = 0;
    s_rx_tail = 0;

    TJC_USART_GPIO_CLK_ENABLE();
    TJC_USART_CLK_ENABLE();

    /* TXD: 复用推挽输出 */
    GPIO_InitStruct.Pin   = TJC_TX_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(TJC_TX_PORT, &GPIO_InitStruct);

    /* RXD: 浮空输入 */
    GPIO_InitStruct.Pin   = TJC_RX_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(TJC_RX_PORT, &GPIO_InitStruct);

    huart_tjc.Instance          = TJC_USART_INSTANCE;
    huart_tjc.Init.BaudRate     = (baudrate > 0u) ? baudrate : TJC_DEFAULT_BAUDRATE;
    huart_tjc.Init.WordLength   = UART_WORDLENGTH_8B;
    huart_tjc.Init.StopBits     = UART_STOPBITS_1;
    huart_tjc.Init.Parity       = UART_PARITY_NONE;
    huart_tjc.Init.Mode         = UART_MODE_TX_RX;
    huart_tjc.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart_tjc.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart_tjc);

    /* 严格按 STM32F103 手册顺序读 SR 再读 DR，清掉上电瞬态毛刺与 ORE/NE/FE/PE 标志 */
    volatile uint32_t dummy_sr = huart_tjc.Instance->SR;
    volatile uint32_t dummy_dr = huart_tjc.Instance->DR;
    (void)dummy_sr;
    (void)dummy_dr;
    __HAL_UART_CLEAR_OREFLAG(&huart_tjc);
    __HAL_UART_CLEAR_NEFLAG(&huart_tjc);
    __HAL_UART_CLEAR_FEFLAG(&huart_tjc);
    __HAL_UART_CLEAR_PEFLAG(&huart_tjc);
    huart_tjc.ErrorCode = HAL_UART_ERROR_NONE;

    HAL_NVIC_SetPriority(TJC_USART_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TJC_USART_IRQn);
    __HAL_UART_ENABLE_IT(&huart_tjc, UART_IT_RXNE);
}

void BSP_TJC_IRQHandler(void)
{
    uint32_t sr = huart_tjc.Instance->SR;

    /* 1. 强 EMI 硬件错误防御：按序读 SR 再读 DR，一次性彻底清除 ORE/NE/FE/PE 并排空残余脏字节 */
    if ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0u) {
        uint8_t data = (uint8_t)(huart_tjc.Instance->DR & 0x00FFu);
        /* 仅当无帧错/噪声错/校验错且 RXNE 有效时才保留数据，否则丢弃受污染脏字节 */
        if ((sr & (USART_SR_NE | USART_SR_FE | USART_SR_PE)) == 0u && (sr & USART_SR_RXNE) != 0u) {
            uint16_t next_head = (uint16_t)((s_rx_head + 1u) % TJC_RX_RING_BUF_SIZE);
            if (next_head != s_rx_tail) {
                s_rx_buf[s_rx_head] = data;
                s_rx_head           = next_head;
            }
        }
        huart_tjc.ErrorCode = HAL_UART_ERROR_NONE;
        return;
    }

    /* 2. 正常单字节接收 */
    if ((sr & USART_SR_RXNE) != 0u) {
        uint8_t  data      = (uint8_t)(huart_tjc.Instance->DR & 0x00FFu);
        uint16_t next_head = (uint16_t)((s_rx_head + 1u) % TJC_RX_RING_BUF_SIZE);
        if (next_head != s_rx_tail) {
            s_rx_buf[s_rx_head] = data;
            s_rx_head           = next_head;
        }
    }
}

void BSP_TJC_SendByte(uint8_t byte)
{
    while ((huart_tjc.Instance->SR & UART_FLAG_TXE) == RESET) {}
    huart_tjc.Instance->DR = byte;
}

void BSP_TJC_SendRaw(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0u) {
        return;
    }
    for (uint16_t i = 0; i < len; i++) {
        BSP_TJC_SendByte(data[i]);
    }
}

void BSP_TJC_SendString(const char *str)
{
    if (str == NULL) {
        return;
    }
    while (*str) {
        BSP_TJC_SendByte((uint8_t)(*str++));
    }
}

void BSP_TJC_SendEnd(void)
{
    BSP_TJC_SendByte(0xFFu);
    BSP_TJC_SendByte(0xFFu);
    BSP_TJC_SendByte(0xFFu);
}

bool BSP_TJC_GetRxByte(uint8_t *p_byte)
{
    if (s_rx_head == s_rx_tail || p_byte == NULL) {
        return false;
    }
    *p_byte   = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) % TJC_RX_RING_BUF_SIZE);
    return true;
}

uint16_t BSP_TJC_GetRxCount(void)
{
    if (s_rx_head >= s_rx_tail) {
        return (uint16_t)(s_rx_head - s_rx_tail);
    }
    return (uint16_t)(TJC_RX_RING_BUF_SIZE - s_rx_tail + s_rx_head);
}

void BSP_TJC_ClearRxBuf(void)
{
    s_rx_tail = s_rx_head;
}
