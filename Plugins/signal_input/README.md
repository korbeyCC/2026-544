# 开关量消抖与通用传感器滤波/FG 监测插件 (`signal_input`)

## 1. 模块组成
- `mid_signal.h/.c`：外部光耦/干接点开关量 5ms 消抖与事件路由（快速安全联锁直达 `SYS_CH_C`，常规触发投递 `SYS_CH_A`）；
- `mid_sensor_util.h/.c`：从强 EMI 电机控制实战沉淀的 2 个零硬件耦合工况工具：
  1. **`MID_AdcFilter_t`（单次快照电流滤波与过流监测）**：DMA 缓冲去极值均值 + 16 点滑动平均，同一快照同步换算 `raw / mV / mA` 杜绝 20 kHz PWM 纹波导致的多读数据打架；内置启动浪涌屏蔽期与“回落即清零”连续过流确认；
  2. **`MID_PulseMonitor_t`（EXTI / FG 脉冲测频与无脉冲堵转判定）**：在 `EXTI_IRQHandler` 中调用 `MID_PulseMon_OnEdgeISR()`（< 0.5 µs，不占定时器），1ms 任务调用 `MID_PulseMon_Update_1ms()` 自动计算频率 Hz、抗单毛刺在转标志，以及与电机 `run_ms` 联动的 `run_no_pulse_ms`（停机或换向死区自动归零，防换向误报堵转）。
