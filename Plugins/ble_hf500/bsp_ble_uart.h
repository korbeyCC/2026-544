/**
 * @file    bsp_ble_uart.h
 * @brief   2026-544 蓝牙模块 (HF-BL500) USART1 DMA + SPSC 无锁环形缓冲驱动接口
 * @details 硬件资源分配（与灯带 TIM2_UP=DMA1_Ch2 彻底零冲突）：
 *          - USART1_TX : PA9  -> DMA1_Channel4 (抢占优先级 6)
 *          - USART1_RX : PA10 -> DMA1_Channel5 循环模式 + IDLE 断帧 (抢占优先级 6)
 *          - 默认串口参数：115200 bps, 8N1, 无校验 (依据 HF-BL500 User Manual V1.36)
 *          - 控制引脚：PB1(WAKEUP 低有效)、PA7(MANUFACTURE 低>5s 恢复出厂)、PA5(BCTS)
 *          - 接收蓄水池：复用 ring_buffer.h/.c 的 256B SPSC 无锁环形缓冲 (支持 Peek + Drop 滑窗解帧)。
 */

#ifndef __BSP_BLE_UART_H
#define __BSP_BLE_UART_H

#include "bsp_main.h"
#include "ring_buffer.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 缓冲区与通信参数常量 (环形缓冲容量必须为 2 的幂)
 * ============================================================================= */
#define BSP_BLE_BAUDRATE            115200u /* HF-BL500 出厂默认波特率 */
#define BSP_BLE_DMA_RX_BUF_SIZE     128u    /* 硬件循环 DMA 接收缓冲大小 */
#define BSP_BLE_RX_RING_SIZE        256u    /* 复用 RingBuf_t 的无锁接收蓄水池容量 (2 的幂) */
#define BSP_BLE_TX_BUF_SIZE         160u    /* DMA 异步发送缓冲大小 (覆盖单帧最大 128B) */

/* =============================================================================
 * 2. 运行统计与状态结构体
 * ============================================================================= */
typedef struct {
    uint32_t rx_total_bytes;  /* 累计成功入队 RingBuf 的总字节数 */
    uint32_t tx_total_bytes;  /* 累计成功通过 DMA 发送的总字节数 */
    uint32_t rx_ring_drops;   /* RingBuf 溢出丢弃字节数 (同步自 rb.overflow) */
    uint32_t rx_event_cnt;    /* DMA HT/TC/IDLE 接收回调触发次数 */
    uint32_t uart_err_cnt;    /* UART 硬件错误 (ORE/FE/NE/PE) 自愈次数 */
} BSP_BLE_Stats_t;

/* =============================================================================
 * 3. 导出驱动接口
 * ============================================================================= */

/**
 * @brief  初始化 USART1 (PA9/PA10)、DMA1_Channel4(TX)、DMA1_Channel5(RX) 与 RingBuf_t
 * @param  无
 * @retval 无
 */
void BSP_BLE_Init(void);

/**
 * @brief  绑定待唤醒的蓝牙解析任务句柄 (收到串口数据时 ISR 自动通过任务通知唤醒该任务)
 * @param  task_handle: 消费者任务句柄 (如 APP_BLE_Task，传 NULL 表示取消通知)
 * @retval 无
 */
void BSP_BLE_BindRxTask(TaskHandle_t task_handle);

/**
 * @brief  获取蓝牙接收 SPSC 环形缓冲控制块指针 (供上层协议直接执行 RingBuf_Peek + Drop 零拷贝滑窗)
 * @param  无
 * @retval 接收环形缓冲控制块指针
 */
RingBuf_t *BSP_BLE_GetRxRing(void);

/**
 * @brief  通过 DMA1_Channel4 异步发送数据至 HF-BL500 (自动等待上包发完并确保 WAKEUP 拉低)
 * @param  data      : 待发送数据指针
 * @param  len       : 发送字节长度 (1 ~ BSP_BLE_TX_BUF_SIZE)
 * @param  timeout_ms: 等待上一包 DMA 发送完成的超时时间 (毫秒，推荐 20~50ms)
 * @retval true-已成功提交 DMA 发送; false-参数非法或等待超时
 */
bool BSP_BLE_Send(const uint8_t *data, uint16_t len, uint32_t timeout_ms);

/**
 * @brief  从接收 RingBuf 批量读取并消耗数据 (仅允许单一消费者任务调用)
 * @param  out_buf: 输出缓冲区指针
 * @param  max_len: 最多读取字节数
 * @retval 实际读出的字节数
 */
uint16_t BSP_BLE_RingRead(uint8_t *out_buf, uint16_t max_len);

/**
 * @brief  查询接收 RingBuf 当前可读字节数
 * @param  无
 * @retval 当前可读字节数 (0 ~ BSP_BLE_RX_RING_SIZE)
 */
uint16_t BSP_BLE_RingAvailable(void);

/**
 * @brief  控制 HF-BL500 的 WAKEUP (PB1) 唤醒/睡眠状态
 * @param  wakeup: true-拉低 PB1 唤醒并使能模块 UART 接收; false-拉高 PB1 允许模块深度休眠
 * @retval 无
 */
void BSP_BLE_SetWakeup(bool wakeup);

/**
 * @brief  读取 HF-BL500 的 BCTS (PA5) 引脚状态
 * @param  无
 * @retval true-高电平; false-低电平
 */
bool BSP_BLE_ReadBcts(void);

/**
 * @brief  获取蓝牙底层串口收发与错误自愈统计快照
 * @param  out: 输出统计结构体指针
 * @retval 无
 */
void BSP_BLE_GetStats(BSP_BLE_Stats_t *out);

/* =============================================================================
 * 4. 中断服务桥接函数 (由 stm32f1xx_it.c 对应 IRQHandler 直接调用)
 * ============================================================================= */

/**
 * @brief  USART1 全局中断处理入口 (供 USART1_IRQHandler 调用)
 * @param  无
 * @retval 无
 */
void BSP_BLE_UartIrqHandler(void);

/**
 * @brief  DMA1_Channel4 (USART1_TX) 中断处理入口 (供 DMA1_Channel4_IRQHandler 调用)
 * @param  无
 * @retval 无
 */
void BSP_BLE_DmaTxIrqHandler(void);

/**
 * @brief  DMA1_Channel5 (USART1_RX) 中断处理入口 (供 DMA1_Channel5_IRQHandler 调用)
 * @param  无
 * @retval 无
 */
void BSP_BLE_DmaRxIrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_BLE_UART_H */
