#ifndef __MID_ROUTER_H
#define __MID_ROUTER_H

/**
 * @file    mid_router.h
 * @brief   三载体通道化事件路由器中间件 (Channel-Based Event Router Middleware) 头文件
 * @details
 *  【核心理念：多载体通道消息发布中心】
 *   1. 路由通道表管理已注册的逻辑通道及其交付载体，支持三种模式：
 *      - SYS_CH_TYPE_QUEUE   : 基于 FreeRTOS xQueue 的 FIFO 队列通道 (用于常规控制/显示交互)；
 *      - SYS_CH_TYPE_MAILBOX : 单槽覆盖邮箱通道，利用 Sys_Event_t.type 低 4 位标记是否已消费 (防积压)；
 *      - SYS_CH_TYPE_NOTIFY  : 基于 FreeRTOS xTaskNotify 的任务通知通道 (1A+1B 融合，用于高实时安全通道)。
 *   2. 1A + 1B 融合任务通知设计 (SYS_CH_TYPE_NOTIFY)：
 *      - [1A 原子位锁存]：通过 SYS_NOTIFY_BIT(src, id, evt_type) 将事件映射为 32 位通知字中的独立 Bit，
 *        采用 eSetBits 原子按位或写入目标任务，并发多故障绝不互相覆盖或被普通事件稀释；
 *      - [1B 完整结构体]：同时将最新 Sys_Event_t 存入通道槽位，拉取时一并还原完整事件与 32 位累积 notify_mask。
 */

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 跨平台与跨项目复用开关 (0: 纯 C 裸机 / 裸机 OSAL, 1: FreeRTOS 环境)
 * ============================================================================= */
#ifndef SYS_ROUTER_USE_FREERTOS
#define SYS_ROUTER_USE_FREERTOS 1
#endif

#if SYS_ROUTER_USE_FREERTOS
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#endif

#if defined(__CC_ARM) || defined(__ARMCC_VERSION)
#pragma anon_unions
#endif

/* =============================================================================
 * 0. 逻辑通道 ID 与三载体通道类型定义 (高低半字节编码)
 * ============================================================================= */

/**
 * @brief 系统逻辑通道 ID 枚举
 * @note  外设驱动 memset 清零事件结构体后，ch_id 默认即为 0 (SYS_CH_A)。
 */
typedef enum {
    SYS_CH_A = 0,            /**< 通道 0 (默认): 控制域 (区域 A) 普通交互通道 */
    SYS_CH_B = 1,            /**< 通道 1: 显示域 (区域 B) 状态机与页面交互通道 */
    SYS_CH_C = 2,            /**< 通道 2: 控制域顶层安全保护通道 (建议注册为 NOTIFY) */
    SYS_CH_D = 3,            /**< 通道 3: 预留扩展通道 (如通信/后台服务专用) */
    SYS_CH_COUNT
} Sys_Channel_ID_t;

/**
 * @brief 交付通道类型与状态编码 (存于 uint8_t type)
 * @details
 *   Bit [7:4] : 交付通道类型 (SYS_CH_TYPE_QUEUE / MAILBOX / NOTIFY)
 *   Bit [3:0] : 附加状态位 (当通道为自创邮箱类型时，记录是否已消费: 1=未消费, 0=已消费)
 */
#define SYS_CH_TYPE_NONE                0x00u  /**< 通道未注册 */
#define SYS_CH_TYPE_QUEUE               0x10u  /**< FreeRTOS xQueue 队列通道 (FIFO 顺序消费) */
#define SYS_CH_TYPE_MAILBOX             0x20u  /**< 单槽覆盖邮箱通道 (仅保留最新事件) */
#define SYS_CH_TYPE_NOTIFY              0x30u  /**< FreeRTOS xTaskNotify 任务通知通道 (1A+1B 融合) */

#define SYS_CH_TYPE_MASK                0xF0u  /**< 高半字节: 通道类型掩码 */
#define SYS_CH_STATE_MASK               0x0Fu  /**< 低半字节: 通道状态掩码 */

#define SYS_MAILBOX_CONSUMED            0x00u  /**< 邮箱状态: 已消费 / 空 */
#define SYS_MAILBOX_UNCONSUMED          0x01u  /**< 邮箱状态: 未消费 / 待处理 */

#define SYS_CH_GET_TYPE(type_byte)      ((uint8_t)((type_byte) & SYS_CH_TYPE_MASK))
#define SYS_CH_GET_STATE(type_byte)     ((uint8_t)((type_byte) & SYS_CH_STATE_MASK))
#define SYS_CH_IS_UNCONSUMED(type_byte) (SYS_CH_GET_STATE(type_byte) == SYS_MAILBOX_UNCONSUMED)

/**
 * @brief 任务通知通道 (SYS_CH_TYPE_NOTIFY) 32 位独立位映射宏
 * @details 将 (source, id, evt_type) 映射为 uint32_t 通知字中的唯一 Bit (0..31)：
 *   - BitIndex[4:3] : source & 0x03   (支持最多 4 类通知源组合)
 *   - BitIndex[2:1] : id & 0x03       (每类支持 4 个独立子故障/信号 ID)
 *   - BitIndex[0]   : evt_type & 0x01 (0=TRIGGER, 1=RELEASE)
 */
#define SYS_NOTIFY_BIT(src, id, evt_type) \
    (1UL << ((((uint32_t)(src) & 0x03UL) << 3) | \
             (((uint32_t)(id)  & 0x03UL) << 1) | \
             ((uint32_t)(evt_type) & 0x01UL)))

/* =============================================================================
 * 1. 公共显示状态、虚拟按键与故障码契约 (解耦控制域与各显示/输入插件)
 * ============================================================================= */

/**
 * @brief 区域 B (显示域) 顶层通用页面状态枚举
 */
typedef enum {
    SYS_DISPLAY_MAIN = 0,    /**< 主监控界面 */
    SYS_DISPLAY_SETTING,     /**< 参数设置界面 */
    SYS_DISPLAY_MANUAL,      /**< 手动调试界面 */
    SYS_DISPLAY_FAULT        /**< 故障报警界面 */
} Sys_Display_Top_t;

/**
 * @brief 通用 HMI 虚拟业务按键 ID (与物理面板按键严格隔离)
 */
typedef enum {
    SYS_HMI_KEY_NONE = 0,
    SYS_HMI_KEY_START,       /**< 启动运行 */
    SYS_HMI_KEY_STOP,        /**< 停止/停机 */
    SYS_HMI_KEY_RESET,       /**< 消警复位 */
    SYS_HMI_KEY_SETTING,     /**< 进入设置页 */
    SYS_HMI_KEY_MANUAL,      /**< 进入手动页 */
    SYS_HMI_KEY_PAGE_BACK,   /**< 返回主界面 */
    SYS_HMI_KEY_SAVE,        /**< 保存参数 */
    SYS_HMI_KEY_CLEAR,       /**< 清零/清除 */
    SYS_HMI_KEY_MAN_OUT1,    /**< 手动调试输出 1 */
    SYS_HMI_KEY_MAN_OUT2,    /**< 手动调试输出 2 */
    SYS_HMI_KEY_MAN_OUT3,    /**< 手动调试输出 3 */
    SYS_HMI_KEY_MAN_OUT4     /**< 手动调试输出 4 */
} Sys_Hmi_Key_ID_t;

/**
 * @brief 系统事件来源鉴别标签 (Tag)
 */
typedef enum {
    SYS_EVT_SRC_KEY = 0,     /**< 面板物理实体按键 (如 mid_Key: K1~K6) */
    SYS_EVT_SRC_SIGNAL,      /**< 开关量输入/光耦干接点 (如 mid_signal) */
    SYS_EVT_SRC_HMI_BTN,     /**< HMI/串口屏触控按钮按压事件 */
    SYS_EVT_SRC_HMI_NUM,     /**< HMI/串口屏数字/参数录入事件 */
    SYS_EVT_SRC_DISP_PAGE,   /**< 页面切换通知事件 (由控制域发布至显示域) */
    SYS_EVT_SRC_MODBUS,      /**< 串口 / RS485 总线控制指令 */
    SYS_EVT_SRC_FAULT,       /**< 硬件保护中断 / 传感器故障 / 越限异常 */
    SYS_EVT_SRC_SYSTEM       /**< 系统内核级通用事件 */
} Sys_Event_Source_t;

/* 兼容历史别名定义 (便于 tjc_hmi 等插件无缝接入) */
#define SYS_EVT_SRC_HMI       SYS_EVT_SRC_HMI_BTN
#define SYS_EVT_SRC_TJC_BTN   SYS_EVT_SRC_HMI_BTN
#define SYS_EVT_SRC_TJC_NUM   SYS_EVT_SRC_HMI_NUM
#define SYS_EVT_SRC_TJC_PAGE  SYS_EVT_SRC_DISP_PAGE

/**
 * @brief 硬件故障事件子动作类型 (触发或解除)
 */
typedef enum {
    MID_FAULT_EVT_TRIGGER = 0, /**< 故障产生/触发 */
    MID_FAULT_EVT_RELEASE      /**< 故障消除/恢复正常 */
} MID_Fault_EventType;

/**
 * @brief 系统统一通用故障码枚举 (新项目可按需扩展)
 */
typedef enum {
    SYS_FAULT_CODE_NONE    = 0, /**< 无故障 */
    SYS_FAULT_CODE_SENSOR  = 1, /**< 传感器断线/脱机/采样异常 */
    SYS_FAULT_CODE_OVERHEAT= 2, /**< 过温/越限保护报警 */
    SYS_FAULT_CODE_EXT_ERR = 3, /**< 外部联锁/相序/急停故障 */
    SYS_FAULT_CODE_COMM    = 4  /**< 通信超时/总线异常 */
} Sys_Fault_Code_t;

/* =============================================================================
 * 2. 统一事件对象定义 (Sys_Event_t: Tagged Union, 固定 16 字节)
 * ============================================================================= */

/**
 * @brief 统一事件对象结构体 (Tagged Union, 固定 16 字节)
 * @warning 保持 signal / fault / raw 中第 0, 1 字节为 (id, event_type)，
 *          且第 4..7 字节为 (notify_mask / param)，以保证 SYS_CH_TYPE_NOTIFY 位图还原一致。
 */
typedef struct {
    uint8_t source;           /**< 事件来源 Tag: Sys_Event_Source_t */
    uint8_t ch_id;            /**< 目标通道 ID: Sys_Channel_ID_t (默认 0 为 SYS_CH_A) */
    uint8_t type;             /**< 高 4 位: 交付通道类型; 低 4 位: 邮箱是否未消费标志 */
    uint8_t reserved;         /**< 4 字节对齐保留 */

    /* 共享内存联合体：不同事件类型的载荷空间重叠 (12 字节) */
    union {
        /* (1) 物理实体按键载荷 (source == SYS_EVT_SRC_KEY) */
        struct {
            uint8_t id;         /**< 键值通道 ID (如 MID_KEY_ID_K1 ~ K6) */
            uint8_t event_type; /**< 按键动作类型 (按下/弹起/长按/连击) */
            uint8_t count;      /**< 连击次数计数器 */
        } key;

        /* (2) 开关量/光耦输入载荷 (source == SYS_EVT_SRC_SIGNAL) */
        struct {
            uint8_t  id;          /**< 信号通道号 (MID_Signal_ID) */
            uint8_t  event_type;  /**< 动作状态: TRIGGER / RELEASE / LONG */
            uint8_t  count;       /**< 触发次数 */
            uint8_t  reserved;    /**< 4 字节对齐保留 */
            uint32_t notify_mask; /**< 任务通知通道 (SYS_CH_TYPE_NOTIFY) 返回的 32 位位图 */
        } signal;

        /* (3) HMI 串口屏触控按键载荷 (source == SYS_EVT_SRC_HMI_BTN) */
        struct {
            uint8_t page_id;    /**< 屏端页面 ID */
            uint8_t comp_id;    /**< 屏端控件 ID */
            uint8_t is_press;   /**< 触控状态: 1-按下, 0-弹起 */
            uint8_t user_id;    /**< 映射后的虚拟业务按键 ID (Sys_Hmi_Key_ID_t) */
        } tjc_btn;

        /* (4) HMI 串口屏数字/参数录入载荷 (source == SYS_EVT_SRC_HMI_NUM) */
        struct {
            uint8_t page_id;    /**< 屏端页面 ID */
            uint8_t comp_id;    /**< 屏端控件 ID */
            uint8_t field_id;   /**< 业务字段 ID */
            uint8_t reserved;   /**< 内存对齐保留 */
            int32_t val_int;    /**< 屏端录入的整型数值 */
            float   val_float;  /**< 屏端录入的浮点数值 */
        } tjc_num;

        /* (5) 显示页面切换通知载荷 (source == SYS_EVT_SRC_DISP_PAGE) */
        struct {
            uint8_t top_status; /**< 目标主页面状态 (Sys_Display_Top_t) */
            uint8_t sub_page;   /**< 目标子分页码或故障附带码 */
        } tjc_page;

        /* (6) 总线/Modbus 指令载荷 (source == SYS_EVT_SRC_MODBUS) */
        struct {
            uint16_t reg_addr;  /**< 寄存器地址 */
            uint16_t value;     /**< 寄存器值 */
            uint8_t  slave_id;  /**< 从站地址 */
            uint8_t  func_code; /**< 功能码 */
        } modbus;

        /* (7) 严重故障保护载荷 (source == SYS_EVT_SRC_FAULT) */
        struct {
            uint8_t  fault_code;  /**< 故障码: Sys_Fault_Code_t */
            uint8_t  event_type;  /**< 动作类型: MID_FAULT_EVT_TRIGGER / RELEASE */
            int16_t  fault_val;   /**< 故障触发时的实测现场数值 (可选) */
            uint32_t notify_mask; /**< 任务通知通道 (SYS_CH_TYPE_NOTIFY) 返回的 32 位位图 */
        } fault;

        /* (8) 通用扁平兼容载荷 (Byte 0=id, Byte 1=event_type, Byte 4..7=param/notify_mask) */
        struct {
            uint8_t  id;
            uint8_t  event_type;
            uint8_t  count;
            uint8_t  reserved;
            uint32_t param;
        } raw;
    };
} Sys_Event_t;

/* =============================================================================
 * 3. 路由分发结果与核心 API
 * ============================================================================= */

typedef enum {
    EVENT_PASS_THROUGH = 0,   /**< 入参为空、通道未注册或队列已满 */
    EVENT_CONSUMED     = 1,   /**< 事件已被拦截消费 */
    EVENT_ROUTED       = 2    /**< 已成功按 ch_id 投递到目标通道 */
} Event_Result_t;

/**
 * @brief  初始化事件路由器引擎 (清空路由通道分配表)
 */
void Sys_Router_Init(void);

/**
 * @brief  注册一个基于 FreeRTOS xQueue 的队列通道 (SYS_CH_TYPE_QUEUE)
 * @param  ch_id: 通道 ID (0 ~ SYS_CH_COUNT-1)
 * @param  depth: 队列深度 (如 8)
 * @return true-注册成功; false-参数非法或内存不足
 */
bool Sys_Router_RegisterQueue(uint8_t ch_id, uint8_t depth);

/**
 * @brief  注册一个单槽覆盖邮箱通道 (SYS_CH_TYPE_MAILBOX)
 * @param  ch_id: 通道 ID (0 ~ SYS_CH_COUNT-1)
 * @return true-注册成功; false-通道号越界
 */
bool Sys_Router_RegisterMailbox(uint8_t ch_id);

#if SYS_ROUTER_USE_FREERTOS
/**
 * @brief  注册一个基于 FreeRTOS xTaskNotify 的任务通知通道 (SYS_CH_TYPE_NOTIFY)
 * @param  ch_id: 通道 ID (如 SYS_CH_C)
 * @param  task_handle: 接收通知的目标任务句柄
 * @return true-注册成功; false-通道号越界或任务句柄为空
 */
bool Sys_Router_RegisterNotify(uint8_t ch_id, TaskHandle_t task_handle);
#endif

/**
 * @brief  查询当前已注册的通道总数
 */
uint8_t Sys_Router_GetRegisteredCount(void);

/**
 * @brief  查询指定通道的注册类型 (SYS_CH_TYPE_NONE / QUEUE / MAILBOX / NOTIFY)
 */
uint8_t Sys_Router_GetChannelType(uint8_t ch_id);

/**
 * @brief  发布事件到目标通道 (根据 p_evt->ch_id 自动按对应载体投递)
 * @param  p_evt: 待发布的事件对象指针
 * @return EVENT_ROUTED: 投递成功; EVENT_PASS_THROUGH: 通道未注册或队列已满
 */
Event_Result_t Sys_Router_Dispatch(const Sys_Event_t *p_evt);

/**
 * @brief  从指定通道非阻塞拉取一个待处理事件
 * @param  ch_id: 目标通道 ID (SYS_CH_A ~ SYS_CH_D)
 * @param  p_evt: 接收事件对象的缓冲区指针
 * @return true-成功取出事件; false-当前通道无待处理事件
 */
bool Sys_Router_Poll(uint8_t ch_id, Sys_Event_t *p_evt);

/**
 * @brief  清空指定通道内的所有待消费事件
 * @param  ch_id: 目标通道 ID
 */
void Sys_Router_Flush(uint8_t ch_id);

/* 兼容别名 */
#define Sys_Event_Dispatch(evt) Sys_Router_Dispatch(evt)

#ifdef __cplusplus
}
#endif

#endif /* __MID_ROUTER_H */
