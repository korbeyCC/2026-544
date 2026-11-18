/**
 * @file    app_tjc.c
 * @brief   陶晶驰 (TJC) 串口屏业务表现层与区域 B (显示域 HSM) 实现 (通用模板)
 */

#include "app_cfg.h"

#if PLUG_ENABLE_TJC_HMI

#include "app_tjc.h"
#include "app_main.h"
#include "mid_tjc.h"
#include "bsp_tjc.h"
#include "mid_router.h"
#include "app_process.h"
#include "app_Data.h"
#include "mid_led.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

/* =============================================================================
 * 1. 区域 B 私有状态与设置页草稿控制块
 * ============================================================================= */

static Sys_Display_Status_t s_disp_status = {
    .topStatus = SYS_DISPLAY_MAIN,
    .subStatus = { .page = 0 },
};

/* 设置页本地草稿: 数值事件在 B 域本地修改并回显，点击保存通过校验后才写入 app_data */
typedef struct {
    uint16_t param_1;
    uint16_t param_2;
    uint16_t param_3;
    uint16_t param_4;
    bool     loaded;
    bool     dirty;
} TJC_Setting_Draft_t;

static TJC_Setting_Draft_t s_setting_draft;

/* =============================================================================
 * 2. 声明式配置表与控件映射 (主界面 / 设置页 / 手动页 / 故障页)
 * ============================================================================= */

static const char PAGE_MAIN[]    = "page0";
static const char PAGE_SETTING[] = "page1";
static const char PAGE_MANUAL[]  = "page2";
static const char PAGE_FAULT[]   = "page3";

#define APP_PAGE_ID_MAIN           0u
#define APP_PAGE_ID_SETTING        1u
#define APP_PAGE_ID_MANUAL         2u
#define APP_PAGE_ID_FAULT          3u

/* 手动/主界面切图 ID 示例 */
#define APP_PIC_OFF                0u
#define APP_PIC_ON                 1u

/* 主界面显示数据缓存 */
static uint16_t s_ui_param1        = 0;
static uint16_t s_ui_run_ticks     = 0;
static uint8_t  s_ui_run_pic       = APP_PIC_OFF;
static uint8_t  s_ui_out_pics[MID_OUT_COUNT];

/* 设置页回显缓存 */
static uint16_t s_ui_set_values[SYS_SET_FIELD_COUNT];

/* 故障页文本影子缓存 */
static char        s_alarm_page_text[160];
static const char *s_last_text_page = NULL;
static char        s_last_page_text[160];

/* 声明式输出映射表 */
static const TJC_ValMap_t s_app_val_maps[] = {
    { PAGE_MAIN,    "n0", &s_ui_param1,                             TJC_TYPE_UINT16 },
    { PAGE_MAIN,    "n1", &s_ui_run_ticks,                          TJC_TYPE_UINT16 },
    { PAGE_SETTING, "x0", &s_ui_set_values[SYS_SET_FIELD_PARAM_1],  TJC_TYPE_UINT16 },
    { PAGE_SETTING, "x1", &s_ui_set_values[SYS_SET_FIELD_PARAM_2],  TJC_TYPE_UINT16 },
    { PAGE_SETTING, "x2", &s_ui_set_values[SYS_SET_FIELD_PARAM_3],  TJC_TYPE_UINT16 },
    { PAGE_SETTING, "x3", &s_ui_set_values[SYS_SET_FIELD_PARAM_4],  TJC_TYPE_UINT16 },
};
#define APP_VAL_MAP_COUNT (sizeof(s_app_val_maps) / sizeof(s_app_val_maps[0]))

static const TJC_PicMap_t s_app_pic_maps[] = {
    { PAGE_MAIN,   "b_start", &s_ui_run_pic            },
    { PAGE_MANUAL, "b0",      &s_ui_out_pics[MID_OUT_1] },
    { PAGE_MANUAL, "b1",      &s_ui_out_pics[MID_OUT_2] },
    { PAGE_MANUAL, "b2",      &s_ui_out_pics[MID_OUT_3] },
    { PAGE_MANUAL, "b3",      &s_ui_out_pics[MID_OUT_4] },
};
#define APP_PIC_MAP_COUNT (sizeof(s_app_pic_maps) / sizeof(s_app_pic_maps[0]))

static const TJC_KeyMap_t s_app_key_maps[] = {
    /* 主界面控制键 -> SYS_CH_A */
    { APP_PAGE_ID_MAIN,    1u, TJC_KEY_ID_START,        NULL, NULL },
    { APP_PAGE_ID_MAIN,    2u, TJC_KEY_ID_STOP,         NULL, NULL },
    { APP_PAGE_ID_MAIN,    3u, TJC_KEY_ID_SETTING,      NULL, NULL },
    { APP_PAGE_ID_MAIN,    4u, TJC_KEY_ID_MANUAL,       NULL, NULL },

    /* 设置页: 保存投递 SYS_CH_B, 返回投递 SYS_CH_A */
    { APP_PAGE_ID_SETTING, 5u, TJC_KEY_ID_SETTING_SAVE, NULL, NULL },
    { APP_PAGE_ID_SETTING, 6u, TJC_KEY_ID_PAGE_BACK,    NULL, NULL },

    /* 手动页 -> SYS_CH_A */
    { APP_PAGE_ID_MANUAL,  1u, TJC_KEY_ID_MAN_OUT1,     NULL, NULL },
    { APP_PAGE_ID_MANUAL,  2u, TJC_KEY_ID_MAN_OUT2,     NULL, NULL },
    { APP_PAGE_ID_MANUAL,  3u, TJC_KEY_ID_MAN_OUT3,     NULL, NULL },
    { APP_PAGE_ID_MANUAL,  4u, TJC_KEY_ID_MAN_OUT4,     NULL, NULL },
    { APP_PAGE_ID_MANUAL,  5u, TJC_KEY_ID_PAGE_BACK,    NULL, NULL },

    /* 故障页消警入口 -> SYS_CH_A */
    { APP_PAGE_ID_FAULT,   1u, TJC_KEY_ID_RESET,        NULL, NULL },
};
#define APP_KEY_MAP_COUNT (sizeof(s_app_key_maps) / sizeof(s_app_key_maps[0]))

static const TJC_InputMap_t s_app_input_maps[] = {
    { APP_PAGE_ID_SETTING, 1u, SYS_SET_FIELD_PARAM_1 },
    { APP_PAGE_ID_SETTING, 2u, SYS_SET_FIELD_PARAM_2 },
    { APP_PAGE_ID_SETTING, 3u, SYS_SET_FIELD_PARAM_3 },
    { APP_PAGE_ID_SETTING, 4u, SYS_SET_FIELD_PARAM_4 },
};
#define APP_INPUT_MAP_COUNT (sizeof(s_app_input_maps) / sizeof(s_app_input_maps[0]))

/* =============================================================================
 * 3. B 域设置页草稿管理 (本地加载、字段更新、校验与提交落盘)
 * ============================================================================= */

static void App_TJC_SyncSettingUiFromDraft(void)
{
    if (!s_setting_draft.loaded) return;

    s_ui_set_values[SYS_SET_FIELD_PARAM_1] = s_setting_draft.param_1;
    s_ui_set_values[SYS_SET_FIELD_PARAM_2] = s_setting_draft.param_2;
    s_ui_set_values[SYS_SET_FIELD_PARAM_3] = s_setting_draft.param_3;
    s_ui_set_values[SYS_SET_FIELD_PARAM_4] = s_setting_draft.param_4;
}

static void App_TJC_LoadSettingDraft(void)
{
    s_setting_draft.param_1 = app_data.param_1;
    s_setting_draft.param_2 = app_data.param_2;
    s_setting_draft.param_3 = app_data.param_3;
    s_setting_draft.param_4 = app_data.param_4;
    s_setting_draft.loaded  = true;
    s_setting_draft.dirty   = false;

    App_TJC_SyncSettingUiFromDraft();
}

static bool App_TJC_StoreSettingField(Sys_Setting_Field_t field, int32_t value)
{
    if (!s_setting_draft.loaded || value < 0 || value > 65535) {
        return false;
    }

    switch (field) {
        case SYS_SET_FIELD_PARAM_1: s_setting_draft.param_1 = (uint16_t)value; break;
        case SYS_SET_FIELD_PARAM_2: s_setting_draft.param_2 = (uint16_t)value; break;
        case SYS_SET_FIELD_PARAM_3: s_setting_draft.param_3 = (uint16_t)value; break;
        case SYS_SET_FIELD_PARAM_4: s_setting_draft.param_4 = (uint16_t)value; break;
        default:                    return false;
    }

    s_setting_draft.dirty = true;
    App_TJC_SyncSettingUiFromDraft();
    return true;
}

static void App_TJC_CommitSettingDraft(void)
{
    const Sys_Control_Status_t *p_ctrl = APP_Process_GetCtrlStatus();
    if (p_ctrl->topStatus != SYS_CTRL_TOP_RUN ||
        p_ctrl->subStatus.mode != SYS_CTRL_RUN_SETTING ||
        !s_setting_draft.loaded) {
        return;
    }

    app_data.param_1 = s_setting_draft.param_1;
    app_data.param_2 = s_setting_draft.param_2;
    app_data.param_3 = s_setting_draft.param_3;
    app_data.param_4 = s_setting_draft.param_4;

    APP_Data_SetDirty();
    s_setting_draft.dirty = false;
    App_TJC_SyncSettingUiFromDraft();
    MID_TJC_RequestForceRefresh();
}

/* =============================================================================
 * 4. 区域 B (显示域 HSM) 状态切换、事件处理与按层渲染
 * ============================================================================= */

static const char *App_Screen_GetPageName(Sys_Display_Top_t top, uint8_t page)
{
    (void)page;
    switch (top) {
        case SYS_DISPLAY_MAIN:    return PAGE_MAIN;
        case SYS_DISPLAY_SETTING: return PAGE_SETTING;
        case SYS_DISPLAY_MANUAL:  return PAGE_MANUAL;
        case SYS_DISPLAY_FAULT:   return PAGE_FAULT;
        default:                  return NULL;
    }
}

static void App_TJC_EnterDisplayState(Sys_Display_Top_t top, uint8_t page)
{
    const char *page_name = App_Screen_GetPageName(top, page);
    if (page_name == NULL) return;

    s_disp_status.topStatus      = top;
    s_disp_status.subStatus.page = page;

    if (top == SYS_DISPLAY_SETTING) {
        App_TJC_LoadSettingDraft();
    } else {
        s_setting_draft.loaded = false;
        s_setting_draft.dirty  = false;
    }

    if (MID_TJC_GetCurrentPage() != page_name) {
        MID_TJC_SetCurrentPage(page_name);
        MID_TJC_UpdateOutputs(false);
    }
}

static void App_TJC_ProcessChannelEvents(void)
{
    Sys_Event_t evt;

    while (Sys_Router_Poll(SYS_CH_B, &evt)) {
        if (evt.source == SYS_EVT_SRC_DISP_PAGE) {
            App_TJC_EnterDisplayState((Sys_Display_Top_t)evt.tjc_page.top_status,
                                      evt.tjc_page.sub_page);
            continue;
        }

        if (s_disp_status.topStatus == SYS_DISPLAY_SETTING) {
            if (evt.source == SYS_EVT_SRC_TJC_NUM) {
                if (evt.tjc_num.field_id < SYS_SET_FIELD_COUNT) {
                    (void)App_TJC_StoreSettingField(
                        (Sys_Setting_Field_t)evt.tjc_num.field_id,
                        evt.tjc_num.val_int);
                }
            } else if (evt.source == SYS_EVT_SRC_TJC_BTN &&
                       evt.tjc_btn.is_press &&
                       evt.tjc_btn.user_id == TJC_KEY_ID_SETTING_SAVE) {
                App_TJC_CommitSettingDraft();
            }
        }
    }
}

static const char *App_GetAlarmText(void)
{
    switch (APP_Process_GetAlarmCode()) {
        case SYS_FAULT_CODE_NONE:     return "Normal";
        case SYS_FAULT_CODE_SENSOR:   return "Sensor Fault";
        case SYS_FAULT_CODE_OVERHEAT: return "Overheat Alarm";
        case SYS_FAULT_CODE_EXT_ERR:  return "Safety Interlock";
        case SYS_FAULT_CODE_COMM:     return "Comm Timeout";
        default:                      return "Unknown Fault";
    }
}

static void App_RefreshFaultPageText(void)
{
    snprintf(s_alarm_page_text, sizeof(s_alarm_page_text),
             "Alarm: %s\r\n%s",
             App_GetAlarmText(),
             APP_Process_GetStateText());

    if (s_last_text_page == PAGE_FAULT &&
        strcmp(s_last_page_text, s_alarm_page_text) == 0) {
        return;
    }

    MID_TJC_SendTxtDirect("b0", s_alarm_page_text);
    s_last_text_page = PAGE_FAULT;
    snprintf(s_last_page_text, sizeof(s_last_page_text), "%s", s_alarm_page_text);
}

static void App_TJC_RenderByState(bool refresh_slow_text)
{
    switch (s_disp_status.topStatus) {
        case SYS_DISPLAY_MAIN: {
            const Process_Status_t *p_proc = APP_Process_GetStatus();
            s_last_text_page = NULL;
            s_ui_param1      = app_data.param_1;
            s_ui_run_ticks   = p_proc->countdown_s;
            s_ui_run_pic     = p_proc->is_running ? APP_PIC_ON : APP_PIC_OFF;
            break;
        }

        case SYS_DISPLAY_SETTING:
            s_last_text_page = NULL;
            break;

        case SYS_DISPLAY_MANUAL:
            s_last_text_page = NULL;
            for (uint8_t i = 0; i < MID_OUT_COUNT; i++) {
                s_ui_out_pics[i] = APP_Process_GetManualOutput(i) ? APP_PIC_ON : APP_PIC_OFF;
            }
            break;

        case SYS_DISPLAY_FAULT:
            if (refresh_slow_text) {
                App_RefreshFaultPageText();
            }
            break;

        default:
            break;
    }

    MID_TJC_UpdateOutputs(false);
}

/* =============================================================================
 * 5. 业务表现层初始化与导出接口
 * ============================================================================= */

void USART1_IRQHandler(void)
{
    BSP_TJC_IRQHandler();
}

void APP_TJC_Init(void)
{
    (void)Sys_Router_RegisterQueue(SYS_CH_B, 8);

    s_disp_status.topStatus      = SYS_DISPLAY_MAIN;
    s_disp_status.subStatus.page = 0;
    s_setting_draft.loaded       = false;
    s_setting_draft.dirty        = false;

    BSP_TJC_Init(TJC_DEFAULT_BAUDRATE);
    MID_TJC_Init();

    MID_TJC_RegisterOutputMaps(s_app_val_maps, APP_VAL_MAP_COUNT,
                               s_app_pic_maps, APP_PIC_MAP_COUNT);
    MID_TJC_RegisterInputMaps(s_app_key_maps, APP_KEY_MAP_COUNT,
                              s_app_input_maps, APP_INPUT_MAP_COUNT);

    MID_TJC_SetCurrentPage(PAGE_MAIN);

    xTaskCreate(APP_TJC_Task, "APP_TJC", APP_CFG_STACK_TJC, NULL, APP_CFG_PRIO_TJC, NULL);
}

const Sys_Display_Status_t *APP_TJC_GetDisplayStatus(void)
{
    return &s_disp_status;
}

void APP_TJC_SetTestText(const char *txt)
{
    MID_TJC_SendTxtDirect("b0", txt);
}

void APP_TJC_SetWidgetText(const char *widget, const char *txt)
{
    MID_TJC_SendTxtDirect(widget, txt);
}

void APP_TJC_SetWidgetVal(const char *widget, uint32_t val)
{
    MID_TJC_SendVal(NULL, widget, val);
}

void APP_TJC_Task(void *pvParameters)
{
    (void)pvParameters;
    uint8_t temp_tick         = 0;
    bool    startup_refreshed = false;

    while (1) {
        if (!APP_Startup_IsReady()) {
            vTaskDelay(pdMS_TO_TICKS(APP_CFG_TJC_PERIOD_MS));
            continue;
        }

        if (!startup_refreshed) {
            MID_TJC_RequestForceRefresh();
            startup_refreshed = true;
        }

        MID_TJC_ProcessRxBytes();
        App_TJC_ProcessChannelEvents();

        bool refresh_slow_text = false;
        if (++temp_tick >= 2u) {
            temp_tick         = 0;
            refresh_slow_text = true;
        }
        App_TJC_RenderByState(refresh_slow_text);

        vTaskDelay(pdMS_TO_TICKS(APP_CFG_TJC_PERIOD_MS));
    }
}

#endif /* PLUG_ENABLE_TJC_HMI */
