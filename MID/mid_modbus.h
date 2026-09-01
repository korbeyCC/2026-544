#ifndef __MID_MODBUS_H
#define __MID_MODBUS_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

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

    uint8_t tx_buf[64];            /* 发送缓冲区 */
    uint8_t rx_buf[64];            /* 接收缓冲区 */
    volatile uint16_t rx_count;    /* 实际接收字节数 */
    volatile uint8_t rx_complete;  /* 接收完成标志 */

    uint16_t timeout_cnt;          /* 超时计数器 (ms) */
    uint8_t last_ex_code;          /* 最近一次异常码 */
    uint16_t expected_reg_cnt;     /* 期望读取寄存器数 */
    uint16_t temp_buf[64];         /* 寄存器解析缓冲区 */

    modbus_read_callback_t read_cb;   /* 读回调 */
    modbus_write_callback_t write_cb; /* 写回调 */
} Modbus_Master_t;

/* --- API 接口声明 (零宏侵入) --- */
void MID_Modbus_InitMaster(Modbus_Master_t *master, UART_HandleTypeDef *huart, uint8_t slave_addr);
void MID_Modbus_Process_1ms(Modbus_Master_t *master);
uint16_t MID_Modbus_CRC16(const uint8_t *pData, uint16_t len);

bool MID_Modbus_ReadRegs(Modbus_Master_t *master, uint16_t start_addr, uint16_t reg_count, modbus_read_callback_t callback);
bool MID_Modbus_WriteSingleReg(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value, modbus_write_callback_t callback);
bool MID_Modbus_WriteMultipleRegs(Modbus_Master_t *master, uint16_t start_addr, uint16_t reg_count, const uint16_t *data, modbus_write_callback_t callback);
void MID_Modbus_WriteSingleRegNoWait(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value);
void MID_Modbus_SetMasterBaudRate(Modbus_Master_t *master, uint32_t baudrate);

#endif /* __MID_MODBUS_H */
