/**
 * @file    bsp_tjc.h
 * @brief   陶晶驰 (TJC) 串口屏板级支持包 (BSP) 头文件
 * @note    负责 USART 硬件底层初始化、环形缓冲收发与 3 字节结束符协议发送：
 *          - 默认复用 USART1 (PA9 TX / PA10 RX), 115200 bps (8-N-1)
 *          - 中断入口由 app_tjc.c 转发至 BSP_TJC_IRQHandler()，未启用插件时零冲突
 */

#ifndef __BSP_TJC_H
#define __BSP_TJC_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 硬件引脚与通信参数配置
 * ============================================================================= */
#define TJC_USART_INSTANCE          USART1
#define TJC_USART_IRQn              USART1_IRQn
#define TJC_USART_CLK_ENABLE()      __HAL_RCC_USART1_CLK_ENABLE()
#define TJC_USART_GPIO_CLK_ENABLE() __HAL_RCC_GPIOA_CLK_ENABLE()

#define TJC_TX_PORT                 GPIOA
#define TJC_TX_PIN                  GPIO_PIN_9

#define TJC_RX_PORT                 GPIOA
#define TJC_RX_PIN                  GPIO_PIN_10

#define TJC_DEFAULT_BAUDRATE        115200u
#define TJC_RX_RING_BUF_SIZE        128u    /**< 接收环形缓冲区深度 */

/* =============================================================================
 * 2. BSP 底层公开接口
 * ============================================================================= */

/**
 * @brief  初始化 TJC 串口通信外设与环形缓冲区
 * @param  baudrate: 通信波特率 (如 115200 或 9600)
 */
void BSP_TJC_Init(uint32_t baudrate);

/**
 * @brief  TJC 串口接收与溢出错误处理例程 (由对应 USARTx_IRQHandler 调用)
 */
void BSP_TJC_IRQHandler(void);

/**
 * @brief  发送单字节原始二进制数据
 */
void BSP_TJC_SendByte(uint8_t byte);

/**
 * @brief  连续发送原始数据块
 */
void BSP_TJC_SendRaw(const uint8_t *data, uint16_t len);

/**
 * @brief  发送以 null 结尾的 ASCII 字符串
 */
void BSP_TJC_SendString(const char *str);

/**
 * @brief  发送陶晶驰协议帧结束符 (0xFF 0xFF 0xFF)
 */
void BSP_TJC_SendEnd(void);

/**
 * @brief  从串口接收环形缓冲区中提取一个字节 (非阻塞)
 * @param  p_byte: 接收到的单字节缓冲区
 * @retval true-提取到数据, false-缓冲区为空
 */
bool BSP_TJC_GetRxByte(uint8_t *p_byte);

/**
 * @brief  获取当前环形缓冲区中的有效数据字节数
 */
uint16_t BSP_TJC_GetRxCount(void);

/**
 * @brief  清空接收环形缓冲区
 */
void BSP_TJC_ClearRxBuf(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_TJC_H */
