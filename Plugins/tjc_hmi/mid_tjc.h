/**
 * @file    mid_tjc.h
 * @brief   陶晶驰 (TJC) 串口屏通用中间件引擎头文件
 * @note    提供 MVP 架构中的 Presenter 通用机制：
 *          - 固定帧按协议长度断帧，0x70 字符串帧按 0xFF 0xFF 0xFF 断帧
 *          - 声明式影子缓存增量对比输出引擎 (页面指针比对 + 增量发送)
 *          - 声明式数值输入映射 (只上报业务字段 ID 与原始值，不直接写业务 RAM)
 *          - 触控按键与数值事件按通道自动分流至 mid_router (SYS_CH_A / SYS_CH_B)
 */

#ifndef __MID_TJC_H
#define __MID_TJC_H

#include "main.h"
#include "mid_router.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 陶晶驰串口屏协议返回事件常量
 * ============================================================================= */
#define TJC_EVT_TOUCH           0x65u /* 控件点击事件 (0x65 + Page + Widget + Press + 3x0xFF) */
#define TJC_EVT_STRING          0x70u /* 字符串变量返回 (以 3x0xFF 结束) */

/*
 * 0x71 协议帧格式: 0x71 + 4 字节小端数据 + 3x0xFF。
 * 约定 4 字节负载结构：
 *   bit0~15  : 16 位无符号数值 (0 ~ 65535)
 *   bit16~23 : page_id
 *   bit24~31 : component_id
 */
#define TJC_EVT_NUM             0x71u

typedef enum {
    TJC_TYPE_UINT16 = 0,
    TJC_TYPE_INT16,
    TJC_TYPE_UINT32,
    TJC_TYPE_INT32
} TJC_DataType_t;

/* 兼容别名: 复用 mid_router.h 中的公共虚拟按键 ID 契约 */
#define TJC_Key_ID_t            Sys_Hmi_Key_ID_t
#define TJC_KEY_ID_NONE         SYS_HMI_KEY_NONE
#define TJC_KEY_ID_START        SYS_HMI_KEY_START
#define TJC_KEY_ID_STOP         SYS_HMI_KEY_STOP
#define TJC_KEY_ID_RESET        SYS_HMI_KEY_RESET
#define TJC_KEY_ID_SETTING      SYS_HMI_KEY_SETTING
#define TJC_KEY_ID_MANUAL       SYS_HMI_KEY_MANUAL
#define TJC_KEY_ID_PAGE_BACK    SYS_HMI_KEY_PAGE_BACK
#define TJC_KEY_ID_SETTING_SAVE SYS_HMI_KEY_SAVE
#define TJC_KEY_ID_CLEAR        SYS_HMI_KEY_CLEAR
#define TJC_KEY_ID_MAN_OUT1     SYS_HMI_KEY_MAN_OUT1
#define TJC_KEY_ID_MAN_OUT2     SYS_HMI_KEY_MAN_OUT2
#define TJC_KEY_ID_MAN_OUT3     SYS_HMI_KEY_MAN_OUT3
#define TJC_KEY_ID_MAN_OUT4     SYS_HMI_KEY_MAN_OUT4

/* =============================================================================
 * 2. 声明式映射配置结构体定义 (存于 ROM)
 * ============================================================================= */

/* 数值输出映射项 */
typedef struct {
    const char     *page_name;    /**< 页面名称常量指针 (直接指针比对过滤) */
    const char     *widget_name;  /**< 控件名称 (如 "x0" / "n0") */
    const void     *p_val;        /**< 目标变量地址 */
    TJC_DataType_t  type;         /**< 数据类型 */
} TJC_ValMap_t;

/* 图片/切图输出映射项 */
typedef struct {
    const char     *page_name;
    const char     *widget_name;
    const uint8_t  *p_pic;        /**< 目标图片 ID 变量地址 */
} TJC_PicMap_t;

/* 触控按键输入映射项 */
typedef struct {
    uint8_t page_id;              /**< 页面 ID */
    uint8_t widget_id;            /**< 控件 ID */
    uint8_t router_key_id;        /**< 虚拟业务按键 ID (Sys_Hmi_Key_ID_t) */
    void (*on_press)(void);       /**< 按下局部回调 (可选) */
    void (*on_release)(void);     /**< 弹起局部回调 (可选) */
} TJC_KeyMap_t;

/* 数值输入映射项 */
typedef struct {
    uint8_t page_id;              /**< 页面 ID */
    uint8_t widget_id;            /**< 控件 ID */
    uint8_t field_id;             /**< 业务字段 ID */
} TJC_InputMap_t;

/* =============================================================================
 * 3. 核心 API 声明 (零宏侵入)
 * ============================================================================= */

void MID_TJC_Init(void);
void MID_TJC_RegisterOutputMaps(const TJC_ValMap_t *val_maps, uint16_t val_count,
                                const TJC_PicMap_t *pic_maps, uint16_t pic_count);
void MID_TJC_RegisterInputMaps(const TJC_KeyMap_t   *key_maps, uint16_t key_count,
                               const TJC_InputMap_t *input_maps, uint16_t input_count);
void MID_TJC_SetCurrentPage(const char *page_name);
const char *MID_TJC_GetCurrentPage(void);
void MID_TJC_RequestForceRefresh(void);
void MID_TJC_UpdateOutputs(bool force);
void MID_TJC_ProcessRxBytes(void);

/* =============================================================================
 * 4. 轻量指令组包 API (零 printf 依赖)
 * ============================================================================= */
void MID_TJC_SendVal(const char *page, const char *widget, uint32_t val);
void MID_TJC_SendPic(const char *page, const char *widget, uint8_t pic_id);
void MID_TJC_SendTxt(const char *page, const char *widget, const char *txt);
void MID_TJC_SendTxtDirect(const char *widget, const char *txt);
void MID_TJC_SendPage(const char *page_name);
void MID_TJC_SendCmd(const char *cmd_str);

#ifdef __cplusplus
}
#endif

#endif /* __MID_TJC_H */
