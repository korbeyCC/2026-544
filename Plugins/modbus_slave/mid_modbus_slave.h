/**
 * @file    mid_modbus_slave.h
 * @brief   通用 Modbus RTU 从站中间件头文件 (多实例、DMA/IT 空闲断帧、原子 0x10 校验、强 EMI 自愈)
 * @details 融合实战沉淀规范 (零宏侵入、零业务耦合)：
 *          1. 点表彻底解耦：通过 Modbus_Slave_Ops_t 回调表对接业务寄存器，中间件零业务字段依赖；
 *          2. 0x10 原子写保护：提供可选 validate_write 预校验回调，整批任一地址或数值越界即整帧拒写；
 *          3. 改站号防失联：提供 MID_ModbusSlave_DeferAddressChange()，先用旧站号回包再切新站号；
 *          4. 串口强抗干扰自愈：自动关闭 DMA 半传输中断 (DMA_IT_HT)，内置 SR->DR 硬件清错与 50ms 看门狗复活；
 *          5. 支持与 Plugins/modbus_master 同时挂载在不同串口上并行运行。
 */

#ifndef __MID_MODBUS_SLAVE_H
#define __MID_MODBUS_SLAVE_H

#include "main.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef MID_MODBUS_SLAVE_MAX_INSTANCES
#define MID_MODBUS_SLAVE_MAX_INSTANCES  4u      /**< 最大并行托管的 Modbus 从站实例数 */
#endif

#ifndef MID_MODBUS_SLAVE_BUF_SIZE
#define MID_MODBUS_SLAVE_BUF_SIZE       128u    /**< 单帧收发缓冲区字节大小 */
#endif

#ifndef MID_MODBUS_SLAVE_MAX_REGS
#define MID_MODBUS_SLAVE_MAX_REGS       32u     /**< 单帧 0x03 / 0x10 允许最大寄存器数量 */
#endif

/* Modbus 标准异常码定义 */
#define MODBUS_SLAVE_EX_ILLEGAL_FUNC    0x01u   /**< 非法功能码 */
#define MODBUS_SLAVE_EX_ILLEGAL_ADDR    0x02u   /**< 非法数据地址 */
#define MODBUS_SLAVE_EX_ILLEGAL_VAL     0x03u   /**< 非法数据值 */

/**
 * @brief 业务层寄存器点表读写回调表 (实现与具体项目完全解耦)
 */
typedef struct {
    /** 读取单个保持寄存器 (返回 false 将自动回异常码 0x02) */
    bool (*read_reg)(uint16_t reg_addr, uint16_t *out_val);

    /** 可选：写入前预校验 (仅检验不改写，用于 0x10 整批原子写保护；传 NULL 则跳过预校验) */
    bool (*validate_write)(uint16_t reg_addr, uint16_t reg_val, uint8_t *out_ex);

    /** 写入单个保持寄存器 (返回 false 时按 *out_ex 回复异常码) */
    bool (*write_reg)(uint16_t reg_addr, uint16_t reg_val, uint8_t func_code, uint8_t *out_ex);

    /** 可选：延时改站号生效后的通知回调 */
    void (*on_addr_changed)(uint8_t new_addr);
} Modbus_Slave_Ops_t;

/**
 * @brief Modbus RTU 从站实例控制块 (调用方持有生命周期)
 */
typedef struct {
    UART_HandleTypeDef *huart;                                  /**< 关联的 HAL 串口句柄 */
    uint8_t             slave_addr;                             /**< 当前本机从站地址 (1 ~ 247) */
    uint8_t             pending_addr;                           /**< 待生效新站号 (回包后切换) */
    bool                use_dma_rx;                             /**< 自动识别: hdmarx != NULL 启用 DMA */
    bool                use_dma_tx;                             /**< 自动识别: hdmatx != NULL 启用 DMA */

    Modbus_Slave_Ops_t  ops;                                    /**< 业务点表回调接口 */

    uint8_t             dma_rx_buf[MID_MODBUS_SLAVE_BUF_SIZE];  /**< HAL ReceiveToIdle 底层接收缓冲 */
    uint8_t             isr_rx_buf[MID_MODBUS_SLAVE_BUF_SIZE];  /**< ISR 快照拷贝缓冲 */
    volatile uint16_t   isr_rx_len;                             /**< ISR 快照有效长度 */
    uint8_t             rx_frame[MID_MODBUS_SLAVE_BUF_SIZE];    /**< 任务层解析工作缓冲 */
    uint8_t             tx_frame[MID_MODBUS_SLAVE_BUF_SIZE];    /**< 发送应答帧缓冲 */

    SemaphoreHandle_t   rx_sem;                                 /**< 帧到达唤醒二值信号量 */
    volatile uint32_t   hw_err_count;                           /**< 累计硬件通信错误计数 */
    volatile uint32_t   rx_frame_count;                         /**< 累计成功处理的有效帧计数 */
} Modbus_Slave_t;

/* =============================================================================
 * 1. 核心初始化、任务驱动与站号管理接口
 * ============================================================================= */

/**
 * @brief  初始化并注册一个 Modbus 从站实例，自动挂载 DMA/IT 空闲接收并关闭半传输中断
 * @param  slave     : 从站实例指针 (调用方静态持有)
 * @param  huart     : 关联的 HAL 串口句柄
 * @param  slave_addr: 初始从站地址 (1 ~ 247)
 * @param  ops       : 业务层寄存器读写回调表指针
 * @retval true-初始化并注册成功, false-参数非法或实例表已满
 */
bool MID_ModbusSlave_Init(Modbus_Slave_t *slave, UART_HandleTypeDef *huart,
                          uint8_t slave_addr, const Modbus_Slave_Ops_t *ops);

/**
 * @brief  自闭环创生一个 Modbus 从站 FreeRTOS 处理任务 (信号量阻塞 + 50ms 串口自愈巡检)
 * @param  slave     : 已初始化的从站实例指针
 * @param  task_name : FreeRTOS 任务名
 * @param  stack_word: 任务堆栈深度 (Word，建议 >= 256)
 * @param  priority  : 任务优先级 (建议 APP_CFG_PRIO_MODBUS)
 * @retval true-任务创建成功, false-创建失败
 */
bool MID_ModbusSlave_StartTask(Modbus_Slave_t *slave, const char *task_name,
                               uint16_t stack_word, UBaseType_t priority);

/**
 * @brief  在 write_reg 回调中请求“先用旧站号回包，应答后再切换新站号”
 * @param  slave   : 从站实例指针
 * @param  new_addr: 新从站地址 (1 ~ 247)
 */
void MID_ModbusSlave_DeferAddressChange(Modbus_Slave_t *slave, uint8_t new_addr);

/**
 * @brief  立即设置从站地址
 */
void MID_ModbusSlave_SetAddress(Modbus_Slave_t *slave, uint8_t slave_addr);

/**
 * @brief  获取当前生效的从站地址
 */
uint8_t MID_ModbusSlave_GetAddress(const Modbus_Slave_t *slave);

/**
 * @brief  处理单帧 Modbus RTU 请求 (校验站号、CRC16 并分发 0x03/0x06/0x10)
 * @retval true-地址与 CRC 均合法并已处理, false-忽略
 */
bool MID_ModbusSlave_ProcessFrame(Modbus_Slave_t *slave, const uint8_t *frame, uint16_t len);

/**
 * @brief  计算标准 Modbus RTU CRC16 校验码 (多项式 0xA001，低字节在前)
 */
uint16_t MID_ModbusSlave_CRC16(const uint8_t *pData, uint16_t len);

/* =============================================================================
 * 2. HAL 中断回调桥接与强 EMI 串口自愈接口 (由 app_main.c 转发)
 * ============================================================================= */

/**
 * @brief  HAL_UARTEx_RxEventCallback 转发入口 (拷贝帧、重挂接收并唤醒从站任务)
 * @retval true-匹配托管从站并已处理, false-非从站串口
 */
bool MID_ModbusSlave_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size);

/**
 * @brief  HAL_UART_ErrorCallback 转发入口 (严格 SR->DR 清错并自动复活接收)
 * @retval true-匹配托管从站并已恢复, false-非从站串口
 */
bool MID_ModbusSlave_OnError(UART_HandleTypeDef *huart);

/**
 * @brief  硬件级彻底清空串口错误状态与残余脏数据 (先 SR 后 DR，防 HAL_BUSY 死锁)
 */
void MID_ModbusSlave_CleanUartHardware(UART_HandleTypeDef *huart);

/**
 * @brief  从站串口常驻监听看门狗巡检与自动复活 (任务空闲超时自动调用)
 * @retval true-检测到异常并执行复活, false-健康
 */
bool MID_ModbusSlave_CheckAndHeal(Modbus_Slave_t *slave);

/* =============================================================================
 * 3. 32 位双寄存器字序换算辅助工具 (大端 ABCD / 小端 CDAB)
 * ============================================================================= */

/** @brief 32 位大端 (ABCD): 高 16 位寄存器在低地址 */
static inline uint16_t MID_MB_U32_Hi16(uint32_t val) { return (uint16_t)((val >> 16) & 0xFFFFu); }
static inline uint16_t MID_MB_U32_Lo16(uint32_t val) { return (uint16_t)(val & 0xFFFFu); }
static inline uint32_t MID_MB_U32_FromABCD(uint16_t reg_hi, uint16_t reg_lo)
{
    return ((uint32_t)reg_hi << 16) | (uint32_t)reg_lo;
}
static inline uint32_t MID_MB_U32_FromCDAB(uint16_t reg_lo, uint16_t reg_hi)
{
    return ((uint32_t)reg_hi << 16) | (uint32_t)reg_lo;
}

#ifdef __cplusplus
}
#endif

#endif /* __MID_MODBUS_SLAVE_H */
