# Modbus RTU 通用从站插件 (`modbus_slave`)

## 1. 特性概述
- **零业务耦合**：通过 `Modbus_Slave_Ops_t` 回调表对接项目点表，支持多实例多串口并行运行；
- **标准功能码与原子 `0x10`**：支持 `0x03` / `0x06` / `0x10` 及标准异常码 (`0x01` / `0x02` / `0x03`)，提供 `validate_write` 预校验保证多寄存器写操作原子性；
- **安全改站号**：`MID_ModbusSlave_DeferAddressChange()` 保证先用旧站号回包、应答发出后再切新站号，防止主机误判丢包；
- **强 EMI 抗干扰自愈**：自动关闭 `DMA_IT_HT` 半传输中断，内置 `SR→DR` 硬件清错与 50 ms 看门狗自动复活；
- **主从共存**：可与 `Plugins/modbus_master` 同时使能并分别挂载在不同串口，`APP/app_main.c` 自动按 `huart` 路由中断。

## 2. 快速接入
1. 在 `APP/app_cfg.h` 开启 `#define PLUG_ENABLE_MODBUS_SLAVE 1`；
2. 实现业务层的 `read_reg` / `validate_write` / `write_reg` 回调表 `Modbus_Slave_Ops_t`；
3. 上电调用 `MID_ModbusSlave_Init(&s_slave, &huartX, addr, &ops)` 与 `MID_ModbusSlave_StartTask(&s_slave, "MB_Slave", APP_CFG_STACK_MODBUS, APP_CFG_PRIO_MODBUS)`。
