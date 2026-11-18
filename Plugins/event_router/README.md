# event_router 三载体通道化事件路由器插件

## 1. 插件概述
`event_router` 是专为 STM32 + FreeRTOS（及裸机可裁剪）多任务协作系统设计的**通道化事件总线 (Channel-Based Event Bus)** 中间件。
它用“显式通道 + 三种交付载体”替代传统的全局共享变量或复杂静态过滤表，从底层保障：
- **高频普通交互不丢包**：FIFO 队列 (`SYS_CH_TYPE_QUEUE`)
- **高频状态/位置指令不积压**：单槽覆盖邮箱 (`SYS_CH_TYPE_MAILBOX`)
- **并发硬件故障零丢失抢占**：1A+1B 融合任务通知 (`SYS_CH_TYPE_NOTIFY`)
- **异构事件强类型安全扩展**：16 字节带标签联合体 (`Sys_Event_t` Tagged Union)

```mermaid
flowchart LR
    subgraph Producers["事件生产者 (中断 / 驱动任务)"]
        P1["物理按键 mid_Key"] -->|"SYS_CH_A"| R
        P2["开关量检测 mid_signal"] -->|"常规->SYS_CH_A / 故障->SYS_CH_C"| R
        P3["串口屏/HMI mid_tjc"] -->|"控制键->SYS_CH_A / 调参保存->SYS_CH_B"| R
        P4["传感器故障监测"] -->|"SYS_CH_C"| R
    end

    R["mid_router 事件路由中心<br/>按 ch_id 分发至对应载体"]

    subgraph Carriers["三种交付载体 & 消费者"]
        R -->|"xTaskNotify eSetBits (1A+1B)"| C["SYS_CH_C: 安全保护位图"] --> A["区域 A 控制域 HSM<br/>APP_Process_Task"]
        R -->|"xQueue FIFO"| A_Q["SYS_CH_A: 控制交互队列"] --> A
        A -->|"发布切页 SYS_EVT_SRC_DISP_PAGE"| R
        R -->|"xQueue FIFO"| B["SYS_CH_B: 显示与设置队列"] --> D["区域 B 显示域 HSM<br/>APP_TJC_Task / APP_MenuTask"]
    end
```

## 2. 目录结构
```text
Plugins/event_router/
├── mid_router.h      # 事件对象定义(Tagged Union)、公共显示/虚拟按键契约、三载体 API
├── mid_router.c      # xQueue / Mailbox / xTaskNotify(1A+1B) 分发、拉取与清空引擎
└── README.md         # 本说明文档
```

## 3. 三种交付载体对比

| 载体类型 | 注册接口 | 底层机制 | 适用场景 |
| --- | --- | --- | --- |
| `SYS_CH_TYPE_QUEUE` | `Sys_Router_RegisterQueue(ch_id, depth)` | FreeRTOS `xQueue` | 按键、触控点击、数值录入、切页消息（顺序不丢包） |
| `SYS_CH_TYPE_MAILBOX` | `Sys_Router_RegisterMailbox(ch_id)` | 单槽覆盖 + `type` 低 4 位未消费标志 | 只关心最新状态的控制指令/遥测覆盖（防积压） |
| `SYS_CH_TYPE_NOTIFY` | `Sys_Router_RegisterNotify(ch_id, task_handle)` | `xTaskNotify(eSetBits)` + 单槽还原 (`1A+1B`) | 急停、相序保护、断偶/超温等硬件安全通道（多故障按位并发不覆盖） |

### 1A + 1B 融合通知机制原理 (`SYS_CH_TYPE_NOTIFY`)
- **1A 原子位锁存**：投递时通过 `SYS_NOTIFY_BIT(source, id, event_type)` 将故障源映射至 32 位通知字中的唯一 Bit，采用 `eSetBits` 原子按位或写入目标任务，多路故障同时到达绝不会互相覆盖；
- **1B 完整事件槽**：同步将完整 `Sys_Event_t` 保留在通道槽位中；消费者调用 `Sys_Router_Poll(SYS_CH_C, &evt)` 时，路由器将原子读出的 32 位累积位图写入 `evt.raw.param`（即 `fault.notify_mask` / `signal.notify_mask`），供控制域逐位安全判定。

## 4. 快速接入指南

### 4.1 总线初始化与通道注册
1. 在 `APP_Init()` 第一层底座中先调用 `Sys_Router_Init()`；
2. 各消费任务在各自初始化函数内声明并注册自己负责的通道：
```c
/* 区域 A (APP_Process_Init): 注册交互队列 SYS_CH_A 与顶层安全通知 SYS_CH_C */
Sys_Router_RegisterQueue(SYS_CH_A, 8);
xTaskCreate(APP_Process_Task, "APP_Process", 256, NULL, 3, &proc_handle);
Sys_Router_RegisterNotify(SYS_CH_C, proc_handle);

/* 区域 B (APP_TJC_Init / APP_DT_HMI_Init): 注册显示队列 SYS_CH_B */
Sys_Router_RegisterQueue(SYS_CH_B, 8);
```

### 4.2 生产者发布事件
驱动层只需包含 `mid_router.h`，将外设动作封装为带标签联合体事件后调用 `Sys_Router_Dispatch()`（自动兼容中断与任务上下文）：
```c
#include "mid_router.h"

Sys_Event_t evt;
memset(&evt, 0, sizeof(evt));   /* ch_id 默认清零即为 SYS_CH_A */
evt.source         = SYS_EVT_SRC_KEY;
evt.key.id         = MID_KEY_ID_K1;
evt.key.event_type = MID_KEY_EVT_PRESS;

Sys_Router_Dispatch(&evt);
```

### 4.3 消费者非阻塞拉取事件
```c
Sys_Event_t safety_evt;
if (Sys_Router_Poll(SYS_CH_C, &safety_evt)) {
    uint32_t mask = safety_evt.raw.param;
    if (mask & SYS_NOTIFY_BIT(SYS_EVT_SRC_SIGNAL, SIGNAL_ID_EXT_ERR, MID_SIGNAL_EVT_TRIGGER)) {
        /* 立即切断强电并切入 FAULT 域 */
    }
}

Sys_Event_t evt;
if (Sys_Router_Poll(SYS_CH_A, &evt)) {
    /* 按区域 A 三层 HSM 状态分发处理 */
}
```
