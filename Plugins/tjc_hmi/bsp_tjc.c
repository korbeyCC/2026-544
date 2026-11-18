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

    HAL_NVIC_SetPriority(TJC_USART_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TJC_USART_IRQn);
    __HAL_UART_ENABLE_IT(&huart_tjc, UART_IT_RXNE);
}

void BSP_TJC_IRQHandler(void)
{
    if (__HAL_UART_GET_FLAG(&huart_tjc, UART_FLAG_RXNE) != RESET) {
        uint8_t  data      = (uint8_t)(huart_tjc.Instance->DR & 0x00FFu);
        uint16_t next_head = (uint16_t)((s_rx_head + 1u) % TJC_RX_RING_BUF_SIZE);
        if (next_head != s_rx_tail) {
            s_rx_buf[s_rx_head] = data;
            s_rx_head           = next_head;
        }
        __HAL_UART_CLEAR_FLAG(&huart_tjc, UART_FLAG_RXNE);
    }

    if (__HAL_UART_GET_FLAG(&huart_tjc, UART_FLAG_ORE) != RESET) {
        __HAL_UART_CLEAR_OREFLAG(&huart_tjc);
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
