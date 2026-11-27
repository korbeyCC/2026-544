# 参数持久化与 PVD 掉电免擦除计数存储插件 (`storage_manager`)

## 1. 双页安全隔离设计
针对 STM32F103 / APM32F103 单页擦除耗时 `20~40 ms` 而半字写入仅需 `~60 us` 的硬件特性，本插件将 Flash 末尾两页职责严格隔离：

| Flash 扇区 | 物理地址 (64KB 器件) | 存放内容 | 写入时机与耗时 |
| :--- | :---: | :--- | :--- |
| **倒数第 1 页 (`Add_ID=0`)** | `0x0800FC00` | 低频工艺参数 `app_data` (带魔数/版本/CRC16) | 仅正常供电时由 `APP_Data_Task` 200ms 轮询写；先 `memcmp` 差异比对，无变化不擦写 |
| **倒数第 2 页 (`Add_ID=1`)** | `0x0800F800` | 高频计数日志 (128 槽 × 8 字节免擦除追加) | PVD 2.9V 掉电中断内**不擦页**直接追加写 8 字节（**~0.25 ms**），上电稳态槽位 ≥ 120 时自动擦页回收 |

## 2. PVD 掉电防丢数据要点
1. `APP_Data_Init()` 在参数页与计数页全部装载完成后，才开启 `__HAL_RCC_PWR_CLK_ENABLE()`、`PWR_PVDLEVEL_7 (2.9 V)`、`EXTI16` 清挂起与 `PVD_IRQn (抢占优先级 0)`；
2. 必须在 `Core/Src/stm32f1xx_it.c` 中保留 `PVD_IRQHandler()` → `HAL_PWR_PVD_IRQHandler()`；
3. 具体项目建议重写 `__weak void APP_Data_OnPvdLoadShed(void)`，在 PVD 触发第一微秒立刻关断电机 PWM、蜂鸣器、LED、光耦等负载，把 3.3V 滤波电容余电全留给写 Flash；
4. 若掉电写完后电压仅是瞬时跌落又恢复至 3.3V，回调会自动执行 `NVIC_SystemReset()` 防止外设停留在卸载态。
