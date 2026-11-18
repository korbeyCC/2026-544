/**
 * @file    mid_tjc.c
 * @brief   陶晶驰 (TJC) 串口屏通用中间件引擎源文件
 */

#include "mid_tjc.h"
#include "bsp_tjc.h"
#include "mid_router.h"
#include <string.h>

#define TJC_MAX_SHADOW_ITEMS     32u /* 支持的最大数值影子缓存项数 */
#define TJC_MAX_PIC_SHADOW_ITEMS 16u /* 支持的最大图片影子缓存项数 */
#define TJC_RX_FRAME_MAX_LEN     32u /* 接收断帧缓冲区最大长度 */

/* 静态映射表指针与长度记录 (由 APP 表现层注册挂载) */
static const TJC_ValMap_t   *s_val_maps    = NULL;
static uint16_t              s_val_count   = 0;
static const TJC_PicMap_t   *s_pic_maps    = NULL;
static uint16_t              s_pic_count   = 0;

static const TJC_KeyMap_t   *s_key_maps    = NULL;
static uint16_t              s_key_count   = 0;
static const TJC_InputMap_t *s_input_maps  = NULL;
static uint16_t              s_input_count = 0;

/* 影子缓存数组 */
static uint32_t s_val_shadow[TJC_MAX_SHADOW_ITEMS];
static uint8_t  s_pic_shadow[TJC_MAX_PIC_SHADOW_ITEMS];

/* 当前页面指针与状态 */
static const char *s_cur_page_name  = NULL;
static const char *s_last_page_name = NULL;
static bool        s_force_refresh  = false;

/* 接收断帧状态机变量 */
static uint8_t  s_rx_frame[TJC_RX_FRAME_MAX_LEN];
static uint16_t s_rx_frame_len  = 0;
static uint8_t  s_tail_ff_count = 0;

/* =============================================================================
 * 1. 基础轻量指令组包实现 (零 printf 依赖)
 * ============================================================================= */

static void TJC_SendUint(uint32_t val)
{
    char    buf[11];
    uint8_t i = 0;
    if (val == 0u) {
        BSP_TJC_SendByte('0');
        return;
    }
    while (val > 0u) {
        buf[i++] = (char)((val % 10u) + '0');
        val /= 10u;
    }
    while (i > 0u) {
        BSP_TJC_SendByte((uint8_t)buf[--i]);
    }
}

static bool TJC_NeedPagePrefix(const char *page)
{
    if (page == NULL || *page == '\0') return false;
    if (s_cur_page_name != NULL && strcmp(page, s_cur_page_name) == 0) return false;
    return true;
}

void MID_TJC_SendVal(const char *page, const char *widget, uint32_t val)
{
    if (widget == NULL) return;
    if (TJC_NeedPagePrefix(page)) {
        BSP_TJC_SendString(page);
        BSP_TJC_SendByte('.');
    }
    BSP_TJC_SendString(widget);
    BSP_TJC_SendString(".val=");
    TJC_SendUint(val);
    BSP_TJC_SendEnd();
}

void MID_TJC_SendPic(const char *page, const char *widget, uint8_t pic_id)
{
    if (widget == NULL) return;
    if (TJC_NeedPagePrefix(page)) {
        BSP_TJC_SendString(page);
        BSP_TJC_SendByte('.');
    }
    BSP_TJC_SendString(widget);
    BSP_TJC_SendString(".picc=");
    TJC_SendUint((uint32_t)pic_id);
    BSP_TJC_SendEnd();
}

void MID_TJC_SendTxt(const char *page, const char *widget, const char *txt)
{
    if (widget == NULL || txt == NULL) return;
    if (TJC_NeedPagePrefix(page)) {
        BSP_TJC_SendString(page);
        BSP_TJC_SendByte('.');
    }
    BSP_TJC_SendString(widget);
    BSP_TJC_SendString(".txt=\"");
    BSP_TJC_SendString(txt);
    BSP_TJC_SendString("\"");
    BSP_TJC_SendEnd();
}

void MID_TJC_SendTxtDirect(const char *widget, const char *txt)
{
    if (widget == NULL || txt == NULL) return;
    BSP_TJC_SendString(widget);
    BSP_TJC_SendString(".txt=\"");
    BSP_TJC_SendString(txt);
    BSP_TJC_SendString("\"");
    BSP_TJC_SendEnd();
}

void MID_TJC_SendPage(const char *page_name)
{
    if (page_name == NULL) return;
    BSP_TJC_SendString("page ");
    BSP_TJC_SendString(page_name);
    BSP_TJC_SendEnd();
}

void MID_TJC_SendCmd(const char *cmd_str)
{
    if (cmd_str == NULL) return;
    BSP_TJC_SendString(cmd_str);
    BSP_TJC_SendEnd();
}

/* =============================================================================
 * 2. 映射表注册与页面管理
 * ============================================================================= */

void MID_TJC_Init(void)
{
    s_val_maps       = NULL;
    s_val_count      = 0;
    s_pic_maps       = NULL;
    s_pic_count      = 0;
    s_key_maps       = NULL;
    s_key_count      = 0;
    s_input_maps     = NULL;
    s_input_count    = 0;
    s_cur_page_name  = NULL;
    s_last_page_name = NULL;
    s_force_refresh  = true;
    s_rx_frame_len   = 0;
    s_tail_ff_count  = 0;

    memset(s_val_shadow, 0xFF, sizeof(s_val_shadow));
    memset(s_pic_shadow, 0xFF, sizeof(s_pic_shadow));
}

void MID_TJC_RegisterOutputMaps(const TJC_ValMap_t *val_maps, uint16_t val_count,
                                const TJC_PicMap_t *pic_maps, uint16_t pic_count)
{
    s_val_maps      = val_maps;
    s_val_count     = val_count;
    s_pic_maps      = pic_maps;
    s_pic_count     = pic_count;
    s_force_refresh = true;
}

void MID_TJC_RegisterInputMaps(const TJC_KeyMap_t   *key_maps, uint16_t key_count,
                               const TJC_InputMap_t *input_maps, uint16_t input_count)
{
    s_key_maps    = key_maps;
    s_key_count   = key_count;
    s_input_maps  = input_maps;
    s_input_count = input_count;
}

void MID_TJC_SetCurrentPage(const char *page_name)
{
    if (page_name != s_cur_page_name) {
        s_cur_page_name = page_name;
    }
}

const char *MID_TJC_GetCurrentPage(void)
{
    return s_cur_page_name;
}

void MID_TJC_RequestForceRefresh(void)
{
    s_force_refresh = true;
}

/* =============================================================================
 * 3. 影子缓存增量对比输出引擎 (Presenter Output Engine)
 * ============================================================================= */

static uint32_t TJC_ReadMapValue(const void *p_val, TJC_DataType_t type)
{
    if (p_val == NULL) return 0;
    switch (type) {
        case TJC_TYPE_UINT16: return (uint32_t)(*(const uint16_t *)p_val);
        case TJC_TYPE_INT16:  return (uint32_t)(*(const int16_t *)p_val);
        case TJC_TYPE_UINT32: return *(const uint32_t *)p_val;
        case TJC_TYPE_INT32:  return (uint32_t)(*(const int32_t *)p_val);
        default:              return 0;
    }
}

void MID_TJC_UpdateOutputs(bool force)
{
    if (s_cur_page_name != s_last_page_name) {
        s_last_page_name = s_cur_page_name;
        if (s_cur_page_name != NULL) {
            MID_TJC_SendPage(s_cur_page_name);
            s_force_refresh = true;
            return; /* 让出本轮调度，给串口屏预留切页渲染时间 */
        }
    }

    if (s_val_maps != NULL && s_val_count > 0u) {
        uint16_t check_count = (s_val_count < TJC_MAX_SHADOW_ITEMS) ? s_val_count : TJC_MAX_SHADOW_ITEMS;
        for (uint16_t i = 0; i < check_count; i++) {
            if (s_val_maps[i].page_name == s_cur_page_name || s_val_maps[i].page_name == NULL) {
                uint32_t cur_val = TJC_ReadMapValue(s_val_maps[i].p_val, s_val_maps[i].type);
                if (cur_val != s_val_shadow[i] || force || s_force_refresh) {
                    s_val_shadow[i] = cur_val;
                    MID_TJC_SendVal(s_val_maps[i].page_name, s_val_maps[i].widget_name, cur_val);
                }
            }
        }
    }

    if (s_pic_maps != NULL && s_pic_count > 0u) {
        uint16_t check_count = (s_pic_count < TJC_MAX_PIC_SHADOW_ITEMS) ? s_pic_count : TJC_MAX_PIC_SHADOW_ITEMS;
        for (uint16_t i = 0; i < check_count; i++) {
            if (s_pic_maps[i].page_name == s_cur_page_name || s_pic_maps[i].page_name == NULL) {
                uint8_t cur_pic = (s_pic_maps[i].p_pic != NULL) ? *(s_pic_maps[i].p_pic) : 0u;
                if (cur_pic != s_pic_shadow[i] || force || s_force_refresh) {
                    s_pic_shadow[i] = cur_pic;
                    MID_TJC_SendPic(s_pic_maps[i].page_name, s_pic_maps[i].widget_name, cur_pic);
                }
            }
        }
    }

    s_force_refresh = false;
}

/* =============================================================================
 * 4. 接收帧解析与事件路由器分发引擎 (Presenter Input Engine)
 * ============================================================================= */

static void TJC_DispatchTouchKey(uint8_t page_id, uint8_t widget_id, bool is_press)
{
    if (s_key_maps == NULL || s_key_count == 0u) return;

    for (uint16_t i = 0; i < s_key_count; i++) {
        if (s_key_maps[i].page_id == page_id && s_key_maps[i].widget_id == widget_id) {
            if (is_press && s_key_maps[i].on_press) {
                s_key_maps[i].on_press();
            } else if (!is_press && s_key_maps[i].on_release) {
                s_key_maps[i].on_release();
            }

            /* 保存键投递至 SYS_CH_B 本地草稿落盘，控制键投递至 SYS_CH_A */
            if (s_key_maps[i].router_key_id != 0u) {
                Sys_Event_t sys_evt;
                memset(&sys_evt, 0, sizeof(sys_evt));
                sys_evt.source           = SYS_EVT_SRC_TJC_BTN;
                sys_evt.ch_id            = (s_key_maps[i].router_key_id == TJC_KEY_ID_SETTING_SAVE)
                                         ? SYS_CH_B
                                         : SYS_CH_A;
                sys_evt.tjc_btn.page_id  = page_id;
                sys_evt.tjc_btn.comp_id  = widget_id;
                sys_evt.tjc_btn.is_press = is_press ? 1u : 0u;
                sys_evt.tjc_btn.user_id  = s_key_maps[i].router_key_id;

                (void)Sys_Router_Dispatch(&sys_evt);
            }
            break;
        }
    }
}

static void TJC_DispatchValueInput(uint8_t page_id, uint8_t widget_id, int32_t val)
{
    if (s_input_maps == NULL || s_input_count == 0u) return;

    for (uint16_t i = 0; i < s_input_count; i++) {
        if (s_input_maps[i].page_id == page_id && s_input_maps[i].widget_id == widget_id) {
            Sys_Event_t sys_evt;
            memset(&sys_evt, 0, sizeof(sys_evt));
            sys_evt.source            = SYS_EVT_SRC_TJC_NUM;
            sys_evt.ch_id             = SYS_CH_B;
            sys_evt.tjc_num.page_id   = page_id;
            sys_evt.tjc_num.comp_id   = widget_id;
            sys_evt.tjc_num.field_id  = s_input_maps[i].field_id;
            sys_evt.tjc_num.val_int   = val;
            sys_evt.tjc_num.val_float = (float)val;

            (void)Sys_Router_Dispatch(&sys_evt);
            break;
        }
    }
}

static void TJC_ParseFrame(const uint8_t *frame, uint16_t len)
{
    if (frame == NULL || len < 4u) return;

    switch (frame[0]) {
        case TJC_EVT_TOUCH:
            if (len >= 7u) {
                TJC_DispatchTouchKey(frame[1], frame[2], (frame[3] == 0x01u));
            }
            break;

        case TJC_EVT_NUM:
            if (len == 8u) {
                uint32_t packed    = ((uint32_t)frame[1])       |
                                     ((uint32_t)frame[2] << 8)  |
                                     ((uint32_t)frame[3] << 16) |
                                     ((uint32_t)frame[4] << 24);
                uint16_t value     = (uint16_t)(packed & 0xFFFFu);
                uint8_t  page_id   = (uint8_t)((packed >> 16) & 0xFFu);
                uint8_t  widget_id = (uint8_t)((packed >> 24) & 0xFFu);
                TJC_DispatchValueInput(page_id, widget_id, (int32_t)value);
            }
            break;

        default:
            break;
    }
}

static void TJC_ResetRxFrame(void)
{
    s_rx_frame_len  = 0;
    s_tail_ff_count = 0;
}

static bool TJC_GetFixedFrameLength(uint8_t head, uint16_t *p_length)
{
    if (p_length == NULL) return false;
    switch (head) {
        case TJC_EVT_TOUCH: *p_length = 7u; return true;
        case TJC_EVT_NUM:   *p_length = 8u; return true;
        default:            return false;
    }
}

static bool TJC_IsFrameHead(uint8_t byte)
{
    return (byte == TJC_EVT_TOUCH ||
            byte == TJC_EVT_NUM ||
            byte == TJC_EVT_STRING);
}

void MID_TJC_ProcessRxBytes(void)
{
    uint8_t byte = 0;

    while (BSP_TJC_GetRxByte(&byte)) {
        if (s_rx_frame_len == 0u && !TJC_IsFrameHead(byte)) {
            continue;
        }

        if (s_rx_frame_len >= TJC_RX_FRAME_MAX_LEN) {
            TJC_ResetRxFrame();
            continue;
        }

        s_rx_frame[s_rx_frame_len++] = byte;

        uint16_t expected_len = 0;
        if (TJC_GetFixedFrameLength(s_rx_frame[0], &expected_len)) {
            if (s_rx_frame_len == expected_len) {
                TJC_ParseFrame(s_rx_frame, s_rx_frame_len);
                TJC_ResetRxFrame();
            }
            continue;
        }

        if (s_rx_frame[0] == TJC_EVT_STRING) {
            if (byte == 0xFFu) {
                s_tail_ff_count++;
            } else {
                s_tail_ff_count = 0;
            }
            if (s_tail_ff_count >= 3u) {
                TJC_ParseFrame(s_rx_frame, s_rx_frame_len);
                TJC_ResetRxFrame();
            }
        }
    }
}
