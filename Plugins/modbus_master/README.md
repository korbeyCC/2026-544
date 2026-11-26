# Modbus RTU 主站与串口 DMA 强抗干扰插件包

## 1. 架构概述
本插件提供零宏侵入、支持多实例并行的 Modbus RTU 主站驱动，同时内置从工业重载/强 EMI 实战项目中沉淀的 **STM32F103 串口 DMA 抗干扰与硬件错误自愈原语**。

```text
Plugins/modbus_master/
├── mid_modbus.h      # 多实例主站控制块、DMA/IT 抗干扰原语、HAL 中断转发接口
├── mid_modbus.c      # 硬件 SR+DR 清标志、中断打标与 1ms 任务层延迟结算状态机
└── README.md         # 插件接入与抗干扰工程规范说明
```

## 2. 核心抗干扰设计规范 (针对电机大电流 EMI / 总线毛刺 / 热插拔)
1. **硬件级严格清标志 (`MID_Modbus_CleanUartHardware`)**：
   - 先调用 `HAL_UART_AbortReceive()` 安全中止异常的 DMA/IT 接收链路（不干扰正在进行的发送）；
   - 严格遵循 STM32F103 参考手册顺序：**先读 `SR` 再读 `DR`**，排空移位寄存器/数据寄存器中残存的脏字节；
   - 清空 `ORE/NE/FE/PE/IDLE` 标志，并强制复位 `huart->ErrorCode = HAL_UART_ERROR_NONE` 与 `huart->RxState = HAL_UART_STATE_READY`，彻底杜绝后续 `HAL_UARTEx_ReceiveToIdle_DMA()` 返回 `HAL_BUSY` 导致串口永久假死。
2. **中断打标 + 任务层延迟结算 (`MID_Modbus_OnError` + `MID_Modbus_Process_1ms`)**：
   - 发生硬件通信错误时，中断回调内仅完成物理层清标志并置位 `master->rx_error = 1`，**绝不在中断内粗暴切 `state = IDLE` 或丢弃回调**；
   - 状态流转与失败回调统一推迟到 1ms 任务层执行，既规避中断与任务态竞态死锁，又保证上层 `comm_error` 计数在 1ms 内准确累加并快速重试（无需盲等 30ms 超时）。
3. **发送前清理 + 发送后按需挂载 DMA + 关闭半传输中断**：
   - 每次下发指令前主动执行硬件清理与接收缓冲区归零，杜绝残余毛刺拼接；
   - 发送完成后才按需挂载 `HAL_UARTEx_ReceiveToIdle_DMA()`（无 RX DMA 时自动降级 `ReceiveToIdle_IT`），并立即关闭 `DMA_IT_HT`（半传输中断），避免长报文达到缓冲区一半时被误截断；
   - 接收完成回调 `MID_Modbus_OnRxEvent()` 内**不重新挂载 DMA**，防止空闲总线杂波持续触发中断重入。
4. **常驻监听串口看门狗自愈 (`MID_Modbus_CheckAndHealUart`)**：
   - 对于非问答式、需要 24 小时常驻 DMA 监听的串口（如工厂产测、上位机主动下发通道），可在 20ms~50ms 周期任务中调用此函数，自动检测 `ORE/NE/FE/PE` 挂起、`RxState != BUSY_RX` 或 `USART_CR3_DMAR` 丢失并自动复活串口。

## 3. 工程接入步骤
1. 在 `APP/app_cfg.h` 中开启 `#define PLUG_ENABLE_MODBUS 1`（开启后 `APP/app_main.c` 自动接管 `HAL_UARTEx_RxEventCallback` 与 `HAL_UART_ErrorCallback` 并转发至本插件）；
2. 在 CubeMX 中为目标串口开启全局中断（抢占优先级配置为 `5` 及以上以兼容 FreeRTOS），推荐为 RX 配置 Normal 模式 DMA；
3. 上电后调用 `MID_Modbus_InitMaster(&master, &huartX, slave_addr)` 注册主站实例；
4. 在 1ms 周期通信任务中轮询 `MID_Modbus_Process_1ms(&master)` 推进状态机。
