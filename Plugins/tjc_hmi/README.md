# TJC HMI 陶晶驰串口屏驱动插件包

## 1. 架构概述
本插件基于 **MVP (Model-View-Presenter) + 声明式映射 + 影子缓存增量更新 + 区域 B 显示 HSM** 设计，适配 STM32F103 + FreeRTOS 平台。

```text
Plugins/tjc_hmi/
├── bsp_tjc.h / .c      # BSP 板级支持包: USART 硬件底层、环形缓冲、3x0xFF 发送、BSP_TJC_IRQHandler
├── mid_tjc.h / .c      # MID 中间件引擎: 协议断帧、声明式影子缓存比对、SYS_CH_A/B 路由推流
├── app_tjc.h / .c      # APP 业务表现层: 区域 B HSM 状态机、设置草稿管理、APP_TJC_Task
└── README.md           # 插件说明文档
```

## 2. 核心设计特性
1. **声明式映射 (Declarative Mapping)**：通过 ROM 常量表 `TJC_ValMap_t`、`TJC_PicMap_t`、`TJC_KeyMap_t`、`TJC_InputMap_t` 完成控件绑定。
2. **影子缓存增量更新**：仅在数值/切图发生变化或切页强刷时发送串口指令，过滤非当前页控件采用常量指针直接比对（免 `strcmp`）。
3. **双域通道解耦**：
   - 控制类触控键 (`0x65`) 投递至 `SYS_CH_A`，由控制域 HSM 裁决模式迁移；
   - 切页通知 (`SYS_EVT_SRC_DISP_PAGE`)、设置数值 (`0x71`) 与保存键通过 `SYS_CH_B` 在显示域本地草稿校验落盘。
4. **中断零冲突设计**：`bsp_tjc.c` 暴露纯硬件中断处理体 `BSP_TJC_IRQHandler()`，仅在 `PLUG_ENABLE_TJC_HMI == 1` 时由 `app_tjc.c` 接管 `USART1_IRQHandler`，未启用时零 RAM/Flash 占用。
