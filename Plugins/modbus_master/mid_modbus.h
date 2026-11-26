/**
 * @file    mid_modbus.h
 * @brief   Modbus RTU 主站中间件 (支持多实例、DMA/IT 空闲中断接收、强 EMI 抗干扰与硬件错误自愈)
 * @note    设计规范 (零宏侵入)：
 *          1. 硬件级防假死：提供 MID_Modbus_CleanUartHardware()，严格按 STM32F103 手册顺序读 SR 再读 DR
 *             彻底清除 ORE/NE/FE/PE 标志与 FIFO 残余脏字节，复位 HAL 句柄状态防 HAL_BUSY 锁死；
 *          2. 中断打标 + 任务层延迟结算：错误回调 MID_Modbus_OnError() 内仅清硬件标志与置位 rx_error，
 *             状态机流转与失败回调统一推迟至 1ms 任务层执行，杜绝竞态死锁并保障上层通信错误计数准确累加；
 *          3. 发送前清理 + 发送后按需挂载接收：避免空闲总线毛刺重入与残余脏字节拼接，并自动关闭 DMA 半传输中断；
 *          4. 提供 MID_Modbus_CheckAndHealUart() 看门狗巡检原语，可供常驻 DMA 监听型串口复用自愈。
 */

#ifndef __MID_MODBUS_H
#define __MID_MODBUS_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 最大并行托管的 Modbus 主站实例数 (零宏侵入，可在编译选项覆盖) */
#ifndef MID_MODBUS_MAX_INSTANCES
#define MID_MODBUS_MAX_INSTANCES 8u
#endif

/* Modbus 状态机状态 */
typedef enum {
    MODBUS_STATE_IDLE = 0,
    MODBUS_STATE_WAIT_READ_RESP,
    MODBUS_STATE_WAIT_WRITE_RESP
} ModbusState;

/* 读写应用层异步回调函数定义 */
typedef void (*modbus_read_callback_t)(uint16_t *pData, uint8_t success);
typedef void (*modbus_write_callback_t)(uint8_t success);

/* Modbus 主站控制结构体 (支持多实例多串口并行通信) */
typedef struct {
    UART_HandleTypeDef *huart;     /* 关联的底层串口句柄 */
    uint8_t slave_addr;            /* 目标从站地址 */
    ModbusState state;             /* 状态机当前状态 */
    bool use_dma_rx;               /* true: 使用 DMA 空闲接收 (hdmarx!=NULL 自动启用); false: IT 空闲接收 */

    uint8_t tx_buf[64];            /* 发送缓冲区 */
    uint8_t rx_buf[64];            /* 接收缓冲区 */
    volatile uint16_t rx_count;    /* 实际接收字节数 */
    volatile uint8_t rx_complete;  /* 接收完成标志 (由中断置位，任务层消费) */
    volatile uint8_t rx_error;     /* 硬件错误标志 (ORE/NE/FE/PE，由中断打标，任务层延迟结算) */
    volatile uint32_t hw_err_count;/* 累计硬件通信错误计数 (便于现场评估 EMI 干扰强度) */

    uint16_t timeout_cnt;          /* 超时计数器 (ms) */
    uint8_t last_ex_code;          /* 最近一次写应答异常码 (0 表示无异常) */
    uint16_t expected_reg_cnt;     /* 期望读取寄存器数 */
    uint16_t temp_buf[32];         /* 寄存器解析缓冲区 (受 64B rx_buf 限制单次最多读 29 个寄存器) */

    modbus_read_callback_t read_cb;   /* 读完成异步回调 */
    modbus_write_callback_t write_cb; /* 写完成异步回调 */
} Modbus_Master_t;

/* =============================================================================
 * 1. 核心初始化、1ms 调度与 CRC 接口
 * ============================================================================= */

/**
 * @brief  初始化并注册一个 Modbus 主站实例 (自动识别是否绑定 RX DMA 并执行硬件级清理)
 * @param  master:     目标主站结构体指针 (调用方持有生命周期)
 * @param  huart:      关联的 HAL 串口句柄
 * @param  slave_addr: 目标从站地址 (1~247)
 */
void MID_Modbus_InitMaster(Modbus_Master_t *master, UART_HandleTypeDef *huart, uint8_t slave_addr);

/**
 * @brief  主站 1ms 周期状态机推进函数 (处理硬件错误延迟结算、超时保护与正常回包解析)
 * @param  master: 目标主站结构体指针
 */
void MID_Modbus_Process_1ms(Modbus_Master_t *master);

/**
 * @brief  计算标准 Modbus RTU CRC16 校验值 (低字节在前，多项式 0xA001)
 * @param  pData: 数据指针
 * @param  len:   参与校验的字节长度
 * @retval 16 位 CRC 校验值
 */
uint16_t MID_Modbus_CRC16(const uint8_t *pData, uint16_t len);

/* =============================================================================
 * 2. 串口硬件底层抗干扰与自愈原语 (可供其它串口 DMA 模块直接复用)
 * ============================================================================= */

/**
 * @brief  硬件级彻底清空串口错误状态与残余脏数据 (防 ORE/NE/FE/PE 导致 DMA 假死)
 * @param  huart: 目标串口句柄
 * @note   严格按序先读 SR 再读 DR 排空脏字节，清除全部错误标志并复位 HAL 句柄状态
 */
void MID_Modbus_CleanUartHardware(UART_HandleTypeDef *huart);

/**
 * @brief  串口接收健康看门狗巡检与自动复活 (适用于常驻监听型 DMA/IT 串口)
 * @param  huart:       目标串口句柄
 * @param  rx_buf:      接收缓冲区指针
 * @param  rx_buf_size: 接收缓冲区大小
 * @retval true-检测到异常并执行了自动复活, false-当前接收状态健康
 */
bool MID_Modbus_CheckAndHealUart(UART_HandleTypeDef *huart, uint8_t *rx_buf, uint16_t rx_buf_size);

/* =============================================================================
 * 3. HAL 中断回调转发接口 (由应用层 HAL_UARTEx_RxEventCallback / HAL_UART_ErrorCallback 调用)
 * ============================================================================= */

/**
 * @brief  串口空闲/接收完成中断转发入口 (仅锁存长度并置位 rx_complete，绝不在中断内重挂 DMA)
 * @param  huart: 触发中断的串口句柄
 * @param  size:  本次接收到的字节数
 * @retval true-已匹配并消费该注册主站, false-非 Modbus 托管串口
 */
bool MID_Modbus_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size);

/**
 * @brief  串口硬件错误中断转发入口 (物理层清理 + 仅打标 rx_error，绝不强切状态机或丢回调)
 * @param  huart: 触发错误的串口句柄
 * @retval true-已匹配并处理该注册主站, false-非 Modbus 托管串口
 */
bool MID_Modbus_OnError(UART_HandleTypeDef *huart);

/* =============================================================================
 * 4. Modbus RTU 读写与动态切波特率业务接口
 * ============================================================================= */

/**
 * @brief  非阻塞读取保持寄存器 (功能码 0x03，单次最多 29 个寄存器)
 */
bool MID_Modbus_ReadRegs(Modbus_Master_t *master, uint16_t start_addr, uint16_t reg_count, modbus_read_callback_t callback);

/**
 * @brief  非阻塞写单个保持寄存器 (功能码 0x06)
 */
bool MID_Modbus_WriteSingleReg(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value, modbus_write_callback_t callback);

/**
 * @brief  非阻塞写多个保持寄存器 (功能码 0x10，单次最多 20 个寄存器)
 */
bool MID_Modbus_WriteMultipleRegs(Modbus_Master_t *master, uint16_t start_addr, uint16_t reg_count, const uint16_t *data, modbus_write_callback_t callback);

/**
 * @brief  单向写单个寄存器 (等待物理移位寄存器 TC 发送完成，不等待从站应答)
 */
void MID_Modbus_WriteSingleRegNoWait(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value);

/**
 * @brief  写单个寄存器并在物理发送完成 (TC) 后立刻切换本地波特率监听应答
 */
bool MID_Modbus_WriteSingleRegThenSwitchBaud(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value, uint32_t baudrate, modbus_write_callback_t callback);

/**
 * @brief  动态重配单个主站波特率 (不拆 MSP/DMA/NVIC)，并清空硬件错误与状态机
 */
void MID_Modbus_SetMasterBaudRate(Modbus_Master_t *master, uint32_t baudrate);

#ifdef __cplusplus
}
#endif

#endif /* __MID_MODBUS_H */
