# 多路无刷/直流电机安全调速与防带速换向插件 (`motor_ctrl`)

## 1. 核心能力
- **零额外任务栈**：仅使用一个 10 ms FreeRTOS 软件定时器推进全部通道状态；
- **档位死区映射**：每路可独立设定 `min_permille`（如 300‰ 起步避开 BLDC 低占空比死区）与 `max_level`；
- **硬件防呆换向死区**：无论业务层是直接切换方向，还是 `Stop()` 后 1 ms 立刻反向启动，本插件都会根据 `stop_ms` 自动补足 `dir_deadtime_ms` (默认 300 ms) 的 `0%` 停稳窗口后再翻转方向引脚；
- **堵转自锁复位与起步屏蔽计时**：`MID_Motor_RequestUnlock()` 输出 `0%` 复位 BLDC 内置堵转锁存；`MID_Motor_GetRunMs()` 配合 `Plugins/signal_input/mid_sensor_util` 实现起步浪涌电流/FG 无脉冲屏蔽。

## 2. 快速接入
1. 在 `APP/app_cfg.h` 中开启 `#define PLUG_ENABLE_MOTOR_CTRL 1`；
2. 准备 `MID_Motor_HwOps_t` 绑定底层 PWM 与方向驱动，上电调用 `MID_Motor_Init(ch_cnt, &ops)`；
3. 按需调用 `MID_Motor_ConfigChannel()` 设置各路档位范围与死区时间。
