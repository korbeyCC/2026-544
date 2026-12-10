/**
 * @file    app_Data.c
 * @brief   2026-544 系统参数持久化存储管理插件实现
 * @details 1. 倒数第 1 页 (Add_ID=0, 0x0800FC00): 存 108 字节 app_data，包含
 *             10 路光区压感校准参数 (zone_cfg[10]) 与 5 项压感交互调参 (对应协议 0x30/0x31)；
 *          2. 写前执行 APP_Data_Clamp() 参数兜底 + Modbus CRC16 + memcmp 差异比对防磨损；
 *          3. 擦页前调用 BSP_WS2812_LockAndWaitIdle() 等待 DMA 帧空闲并加锁，彻底杜绝灯带花屏；
 *          4. 提供 APP_Data_ApplyToRuntime() / APP_Data_SyncFromRuntime() / APP_Data_ResetTuningDefault()
 *             供系统开机装载与蓝牙协议指令直接调用。
 */

#include "app_Data.h"
#include "bsp_FLASH.h"
#include "mid_FLASH.h"
#include "bsp_ws2812.h"
#include "crc16.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>
#include <string.h>

/* 编译期结构体布局断言：确保严格 108 字节且 4 字节对齐，无隐式填充 */
typedef char APP_DATA_SIZE_ASSERT[(sizeof(APP_DATA_HandleTypeDef) == 108u) ? 1 : -1];
typedef char APP_DATA_ALIGN_ASSERT[((sizeof(APP_DATA_HandleTypeDef) % 4u) == 0u) ? 1 : -1];

#define APP_FLASH_CFG_PAGE_ID       0u      /**< 工艺参数所在扇区索引 (倒数第 1 页) */
#define APP_FLASH_CNT_PAGE_ID       1u      /**< 高频计数日志所在扇区索引 (倒数第 2 页) */
#define APP_CNT_COMPACT_THRESH      120u    /**< 上电稳态触发整页回收的已用槽位阈值 */

/* 10 路光区校准与 5 项交互调参合法上下限 (严格对齐 V1.1 规格书 0x30 / 0x31) */
#define APP_DATA_ADC_MIN_MAX        4000u   /**< 静态零点 ADC 上限 */
#define APP_DATA_FORCE_MIN_G        100u    /**< 满格压力下限 (g) */
#define APP_DATA_FORCE_MAX_G        20000u  /**< 满格压力上限 (g) */
#define APP_DATA_CURVE_K_MIN        50u     /**< 灵敏度补偿下限 (0.050x) */
#define APP_DATA_CURVE_K_MAX        5000u   /**< 灵敏度补偿上限 (5.000x) */
#define APP_DATA_PRESS_TH_MIN       1u      /**< 有效按下门限下限 (‰) */
#define APP_DATA_PRESS_TH_MAX       500u    /**< 有效按下门限上限 (‰) */
#define APP_DATA_DELTA_TH_MIN       1u      /**< 涟漪触发增量下限 (‰) */
#define APP_DATA_DELTA_TH_MAX       500u    /**< 涟漪触发增量上限 (‰) */
#define APP_DATA_UNLOCK_PM_MIN      50u     /**< 回退解锁剩余比例下限 (‰) */
#define APP_DATA_UNLOCK_PM_MAX      900u    /**< 回退解锁剩余比例上限 (‰) */
#define APP_DATA_GUARD_MS_MAX       2000u   /**< 全局涟漪保护时长上限 (ms) */
#define APP_DATA_WHITEN_PM_MAX      5000u   /**< 局部泛白倍率上限 (‰) */

/**
 * @brief 倒数第 2 页免擦除追加计数槽结构体 (严格 8 字节 = 4 半字)
 */
typedef struct {
    uint32_t count_val;     /**< 32 位主计数值 */
    uint16_t aux_val;       /**< 16 位辅助记忆值 */
    uint16_t crc16;         /**< 前 6 字节 Modbus CRC16 校验码 */
} APP_CountLogSlot_t;

#define APP_CNT_SLOT_MAX            (STM32_SECTOR_SIZE / sizeof(APP_CountLogSlot_t))

APP_DATA_HandleTypeDef app_data;
volatile uint8_t       EEPROMSet   = 0u;
volatile bool          g_sys_ready = false;

/* 倒数第 2 页高频计数运行值与上次落盘快照 */
static volatile uint32_t s_pvd_count       = 0u;
static volatile uint16_t s_pvd_aux         = 0u;
#if APP_CFG_ENABLE_PVD_COUNT_LOG
static uint32_t          s_saved_pvd_count = 0u;
static uint16_t          s_saved_pvd_aux   = 0u;
static uint16_t          s_cnt_next_slot   = 0u;
#endif

/**
 * @brief  计算 app_data 结构体前 106 字节的 Modbus CRC16
 * @param  cfg: 参数结构体指针
 * @retval 16 位 CRC 校验码
 */
static uint16_t AppData_CalcCrc16(const APP_DATA_HandleTypeDef *cfg)
{
    return CRC16_Modbus((const uint8_t *)cfg,
                        (uint16_t)offsetof(APP_DATA_HandleTypeDef, crc16));
}

/**
 * @brief  将 5 项压感交互调参填入出厂默认值
 * @param  cfg: 目标参数结构体指针
 * @retval 无
 */
static void AppData_FillDefaultTuning(APP_DATA_HandleTypeDef *cfg)
{
    cfg->press_active_th  = SPHERE_PRESS_ACTIVE_TH;
    cfg->ripple_delta_th  = SPHERE_RIPPLE_DELTA_TH;
    cfg->unlock_remain_pm = SPHERE_UNLOCK_REMAIN_PM;
    cfg->ripple_guard_ms  = SPHERE_RIPPLE_GUARD_MS;
    cfg->whiten_coeff_pm  = SPHERE_ZONE_WHITEN_COEFF_PM;
}

/**
 * @brief  将 10 路光区压感校准参数填入出厂默认值
 * @param  cfg: 目标参数结构体指针
 * @retval 无
 */
static void AppData_FillDefaultZones(APP_DATA_HandleTypeDef *cfg)
{
    for (uint8_t ch = 0u; ch < APP_FSR_CH_COUNT; ch++) {
        cfg->zone_cfg[ch].sensor_type = (ch < 7u) ? (uint8_t)APP_FSR_TYPE_RPC30 : (uint8_t)APP_FSR_TYPE_RFC18;
        cfg->zone_cfg[ch].reserved    = 0u;
        cfg->zone_cfg[ch].adc_min     = 0u;
        cfg->zone_cfg[ch].force_max_g = APP_FSR_DEFAULT_FORCE_MAX_G;
        cfg->zone_cfg[ch].curve_k     = (ch < 7u) ? APP_FSR_DEFAULT_CURVE_K_RPC30 : APP_FSR_DEFAULT_CURVE_K_RFC18;
    }
}

#if APP_CFG_ENABLE_PVD_COUNT_LOG
/**
 * @brief  计算单条计数日志槽的 Modbus CRC16
 * @param  slot: 计数槽指针
 * @retval 16 位 CRC 校验码
 */
static uint16_t AppData_CalcSlotCrc16(const APP_CountLogSlot_t *slot)
{
    return CRC16_Modbus((const uint8_t *)slot,
                        (uint16_t)offsetof(APP_CountLogSlot_t, crc16));
}

/**
 * @brief  判断指定计数槽是否为未写入的全 FF 擦除态
 * @param  slot: 计数槽指针
 * @retval true-未写入空槽; false-已有数据
 */
static bool AppData_IsSlotErased(const APP_CountLogSlot_t *slot)
{
    return (slot->count_val == 0xFFFFFFFFu &&
            slot->aux_val == 0xFFFFu &&
            slot->crc16 == 0xFFFFu);
}

/**
 * @brief  上电稳态下扫描倒数第 2 页恢复最后一条有效计数，并在将满/脏页时安全擦页整理
 * @param  无
 * @retval 无
 */
static void AppData_CountPageInit(void)
{
    uint32_t           page_base     = MID_FLASH_AddressTransition(APP_FLASH_CNT_PAGE_ID);
    int16_t            last_used_idx = -1;
    bool               has_valid     = false;
    APP_CountLogSlot_t latest_valid  = { 0u, 0u, 0u };

    for (uint16_t i = 0u; i < APP_CNT_SLOT_MAX; i++) {
        APP_CountLogSlot_t slot;
        uint32_t           addr = page_base + (uint32_t)i * (uint32_t)sizeof(APP_CountLogSlot_t);
        MID_FLASH_ReadData(&addr, (uint16_t)sizeof(APP_CountLogSlot_t), (uint16_t *)&slot);

        if (!AppData_IsSlotErased(&slot)) {
            last_used_idx = (int16_t)i;
            if (slot.crc16 == AppData_CalcSlotCrc16(&slot)) {
                latest_valid = slot;
                has_valid    = true;
            }
        }
    }

    if (has_valid) {
        s_pvd_count = latest_valid.count_val;
        s_pvd_aux   = latest_valid.aux_val;
    } else {
        s_pvd_count = 0u;
        s_pvd_aux   = 0u;
    }

    s_saved_pvd_count = s_pvd_count;
    s_saved_pvd_aux   = s_pvd_aux;
    s_cnt_next_slot   = (uint16_t)(last_used_idx + 1);

    bool need_compact = (s_cnt_next_slot >= APP_CNT_COMPACT_THRESH) ||
                        (!has_valid && last_used_idx >= 0);
    if (need_compact) {
        APP_CountLogSlot_t rec;
        rec.count_val = s_saved_pvd_count;
        rec.aux_val   = s_saved_pvd_aux;
        rec.crc16     = AppData_CalcSlotCrc16(&rec);

        uint32_t target_addr = page_base;
        __disable_irq();
        MID_FLASH_Unlock();
        MID_FLASH_ErasePage(page_base);
        if (has_valid) {
            MID_FLASH_WrithData(&target_addr, (uint16_t)sizeof(APP_CountLogSlot_t), (uint16_t *)&rec);
            s_cnt_next_slot = 1u;
        } else {
            s_cnt_next_slot = 0u;
        }
        MID_FLASH_Lock();
        __enable_irq();
    }
}
#endif

#if APP_CFG_ENABLE_PVD_PROTECT
/**
 * @brief  配置并使能硬件 PVD 2.9V 掉电监测中断
 * @param  无
 * @retval 无
 */
static void AppData_EnablePvdProtect(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();

    PWR_PVDTypeDef pvd_cfg;
    pvd_cfg.PVDLevel = PWR_PVDLEVEL_7;
    pvd_cfg.Mode     = PWR_PVD_MODE_IT_RISING;
    HAL_PWR_ConfigPVD(&pvd_cfg);
    HAL_PWR_EnablePVD();

    __HAL_PWR_PVD_EXTI_CLEAR_FLAG();
    HAL_NVIC_SetPriority(PVD_IRQn, 0u, 0u);
    HAL_NVIC_EnableIRQ(PVD_IRQn);
}
#endif

/**
 * @brief  对参数结构体执行合法上下限钳位与保留位清零
 * @param  cfg: 待校验限幅的参数结构体指针
 * @retval 无
 */
void APP_Data_Clamp(APP_DATA_HandleTypeDef *cfg)
{
    if (cfg == NULL) {
        return;
    }

    /* 1. 预留扩展字段清零，避免随机残留破坏 memcmp 与 CRC16 确定性 */
    memset(cfg->reserved, 0, sizeof(cfg->reserved));

    /* 2. 10 路光区压感校准参数逐项钳位 */
    for (uint8_t ch = 0u; ch < APP_FSR_CH_COUNT; ch++) {
        APP_FSR_ChConfig_t *zc = &cfg->zone_cfg[ch];
        if (zc->sensor_type > (uint8_t)APP_FSR_TYPE_RFC18) {
            zc->sensor_type = (ch < 7u) ? (uint8_t)APP_FSR_TYPE_RPC30 : (uint8_t)APP_FSR_TYPE_RFC18;
        }
        zc->reserved = 0u;
        if (zc->adc_min > APP_DATA_ADC_MIN_MAX) {
            zc->adc_min = APP_DATA_ADC_MIN_MAX;
        }
        if (zc->force_max_g == 0u) {
            zc->force_max_g = APP_FSR_DEFAULT_FORCE_MAX_G;
        } else if (zc->force_max_g < APP_DATA_FORCE_MIN_G) {
            zc->force_max_g = APP_DATA_FORCE_MIN_G;
        } else if (zc->force_max_g > APP_DATA_FORCE_MAX_G) {
            zc->force_max_g = APP_DATA_FORCE_MAX_G;
        }
        if (zc->curve_k == 0u) {
            zc->curve_k = (zc->sensor_type == (uint8_t)APP_FSR_TYPE_RPC30)
                              ? APP_FSR_DEFAULT_CURVE_K_RPC30
                              : APP_FSR_DEFAULT_CURVE_K_RFC18;
        } else if (zc->curve_k < APP_DATA_CURVE_K_MIN) {
            zc->curve_k = APP_DATA_CURVE_K_MIN;
        } else if (zc->curve_k > APP_DATA_CURVE_K_MAX) {
            zc->curve_k = APP_DATA_CURVE_K_MAX;
        }
    }

    /* 4. 5 项压感交互调参严格按 V1.1 规格书 0x31 区间钳位 */
    if (cfg->press_active_th < APP_DATA_PRESS_TH_MIN) {
        cfg->press_active_th = APP_DATA_PRESS_TH_MIN;
    } else if (cfg->press_active_th > APP_DATA_PRESS_TH_MAX) {
        cfg->press_active_th = APP_DATA_PRESS_TH_MAX;
    }

    if (cfg->ripple_delta_th < APP_DATA_DELTA_TH_MIN) {
        cfg->ripple_delta_th = APP_DATA_DELTA_TH_MIN;
    } else if (cfg->ripple_delta_th > APP_DATA_DELTA_TH_MAX) {
        cfg->ripple_delta_th = APP_DATA_DELTA_TH_MAX;
    }

    if (cfg->unlock_remain_pm < APP_DATA_UNLOCK_PM_MIN) {
        cfg->unlock_remain_pm = APP_DATA_UNLOCK_PM_MIN;
    } else if (cfg->unlock_remain_pm > APP_DATA_UNLOCK_PM_MAX) {
        cfg->unlock_remain_pm = APP_DATA_UNLOCK_PM_MAX;
    }

    if (cfg->ripple_guard_ms > APP_DATA_GUARD_MS_MAX) {
        cfg->ripple_guard_ms = APP_DATA_GUARD_MS_MAX;
    }

    if (cfg->whiten_coeff_pm > APP_DATA_WHITEN_PM_MAX) {
        cfg->whiten_coeff_pm = APP_DATA_WHITEN_PM_MAX;
    }
}

/**
 * @brief  PVD 掉电瞬间高耗电外设紧急卸载钩子 (__weak)
 * @param  无
 * @retval 无
 */
__weak void APP_Data_OnPvdLoadShed(void)
{
    /* 如后续启用 PVD，可在此第一时间关断灯带电源释放滤波电容余电 */
}

/**
 * @brief  初始化存储管理插件 (装载 Flash 末页参数、校验恢复并创建 200ms 守护任务)
 * @param  无
 * @retval 无
 */
void APP_Data_Init(void)
{
    /* 1. 装载倒数第 1 页工艺参数，校验魔数、版本号与 CRC16 */
    uint32_t addr = MID_FLASH_AddressTransition(APP_FLASH_CFG_PAGE_ID);
    MID_FLASH_ReadData(&addr, (uint16_t)sizeof(APP_DATA_HandleTypeDef), (uint16_t *)&app_data);

    if (app_data.magic_number != APP_CFG_DATA_MAGIC_NUMBER ||
        app_data.struct_version != APP_CFG_DATA_STRUCT_VERSION ||
        app_data.crc16 != AppData_CalcCrc16(&app_data)) {
        APP_Data_ResetDefault();
    } else {
        APP_Data_Clamp(&app_data);
    }

#if APP_CFG_ENABLE_PVD_COUNT_LOG
    /* 2. 从倒数第 2 页恢复免擦除追加计数值 */
    AppData_CountPageInit();
#endif

    g_sys_ready = true;

#if APP_CFG_ENABLE_PVD_PROTECT
    /* 3. 数据页全部就绪后再开启硬件 PVD 2.9V 掉电中断 */
    AppData_EnablePvdProtect();
#endif

    /* 4. 插件自闭环创生参数持久化守护任务 */
    xTaskCreate(APP_Data_Task, "APP_Data", APP_CFG_STACK_DATA, NULL, APP_CFG_PRIO_DATA, NULL);
}

/**
 * @brief  恢复全部参数为出厂默认值并立即落盘
 * @param  无
 * @retval 无
 */
void APP_Data_ResetDefault(void)
{
    bool sched_running = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched_running) {
        taskENTER_CRITICAL();
    }

    memset(&app_data, 0, sizeof(app_data));
    app_data.magic_number   = APP_CFG_DATA_MAGIC_NUMBER;
    app_data.struct_version = APP_CFG_DATA_STRUCT_VERSION;
    AppData_FillDefaultZones(&app_data);
    AppData_FillDefaultTuning(&app_data);

    if (sched_running) {
        taskEXIT_CRITICAL();
    }

    (void)APP_Data_Storage();
}

/**
 * @brief  仅将 5 项压感交互调参恢复为出厂默认值并同步至运行态 (保留光区标定)
 * @param  save_flash: true-立即落盘至 Flash; false-仅更新 RAM
 * @retval true-执行成功; false-Flash 写入失败
 */
bool APP_Data_ResetTuningDefault(bool save_flash)
{
    bool sched_running = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched_running) {
        taskENTER_CRITICAL();
    }

    AppData_FillDefaultTuning(&app_data);
    g_light_tuning.press_active_th  = app_data.press_active_th;
    g_light_tuning.ripple_delta_th  = app_data.ripple_delta_th;
    g_light_tuning.unlock_remain_pm = app_data.unlock_remain_pm;
    g_light_tuning.ripple_guard_ms  = app_data.ripple_guard_ms;
    g_light_tuning.whiten_coeff_pm  = app_data.whiten_coeff_pm;

    if (sched_running) {
        taskEXIT_CRITICAL();
    }

    if (save_flash) {
        return APP_Data_Storage();
    }
    return true;
}

/**
 * @brief  将 app_data 中的 10 路光区配置与 5 项交互调参同步应用至运行态全局变量
 * @param  无
 * @retval 无
 */
void APP_Data_ApplyToRuntime(void)
{
    bool sched_running = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched_running) {
        taskENTER_CRITICAL();
    }

    memcpy(g_fsr_cfg, app_data.zone_cfg, sizeof(app_data.zone_cfg));
    g_light_tuning.press_active_th  = app_data.press_active_th;
    g_light_tuning.ripple_delta_th  = app_data.ripple_delta_th;
    g_light_tuning.unlock_remain_pm = app_data.unlock_remain_pm;
    g_light_tuning.ripple_guard_ms  = app_data.ripple_guard_ms;
    g_light_tuning.whiten_coeff_pm  = app_data.whiten_coeff_pm;

    if (sched_running) {
        taskEXIT_CRITICAL();
    }
}

/**
 * @brief  将运行态 g_fsr_cfg[10] 与 g_light_tuning 的 5 项交互调参回写至 app_data
 * @param  无
 * @retval 无
 */
void APP_Data_SyncFromRuntime(void)
{
    bool sched_running = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched_running) {
        taskENTER_CRITICAL();
    }

    memcpy(app_data.zone_cfg, g_fsr_cfg, sizeof(app_data.zone_cfg));
    app_data.press_active_th  = g_light_tuning.press_active_th;
    app_data.ripple_delta_th  = g_light_tuning.ripple_delta_th;
    app_data.unlock_remain_pm = g_light_tuning.unlock_remain_pm;
    app_data.ripple_guard_ms  = g_light_tuning.ripple_guard_ms;
    app_data.whiten_coeff_pm  = g_light_tuning.whiten_coeff_pm;
    APP_Data_Clamp(&app_data);

    if (sched_running) {
        taskEXIT_CRITICAL();
    }
}

/**
 * @brief  将当前 app_data 写入 Flash 倒数第 1 页 (带限幅、CRC16、差异比对、WS2812B 锁定与回读校验)
 * @param  无
 * @retval true-落盘成功或数据无变化跳过擦写; false-写后回读校验失败
 */
bool APP_Data_Storage(void)
{
    APP_DATA_HandleTypeDef snap;
    APP_DATA_HandleTypeDef flash_copy;

    /* 1. 临界区限幅、计算 CRC16 并深拷贝确定性快照 (杜绝隐式填充差异) */
    bool sched_running = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched_running) {
        taskENTER_CRITICAL();
    }
    APP_Data_Clamp(&app_data);
    app_data.magic_number   = APP_CFG_DATA_MAGIC_NUMBER;
    app_data.struct_version = APP_CFG_DATA_STRUCT_VERSION;
    app_data.crc16          = AppData_CalcCrc16(&app_data);
    memcpy(&snap, &app_data, sizeof(snap));
    if (sched_running) {
        taskEXIT_CRITICAL();
    }

    /* 2. 写前比对 Flash 现有内容，无变化直接跳过擦写以保护 Flash 寿命 */
    uint32_t read_addr = MID_FLASH_AddressTransition(APP_FLASH_CFG_PAGE_ID);
    MID_FLASH_ReadData(&read_addr, (uint16_t)sizeof(APP_DATA_HandleTypeDef), (uint16_t *)&flash_copy);
    if (memcmp(&snap, &flash_copy, sizeof(APP_DATA_HandleTypeDef)) == 0) {
        return true;
    }

    /* 3. 等待灯带 DMA 帧空闲并加锁，防止擦页挂起 20~40ms 期间导致灯带闪花 */
    (void)BSP_WS2812_LockAndWaitIdle(15u);

    /* 4. 关中断安全擦除并写入倒数第 1 页 */
    uint32_t base_addr   = MID_FLASH_AddressTransition(APP_FLASH_CFG_PAGE_ID);
    uint32_t target_addr = base_addr;

    __disable_irq();
    MID_FLASH_Unlock();
    MID_FLASH_ErasePage(base_addr);
    MID_FLASH_WrithData(&target_addr, (uint16_t)sizeof(APP_DATA_HandleTypeDef), (uint16_t *)&snap);
    MID_FLASH_Lock();
    __enable_irq();

    /* 5. 恢复灯带刷新许可 */
    BSP_WS2812_Unlock();

    /* 6. 写后回读校验 */
    read_addr = base_addr;
    MID_FLASH_ReadData(&read_addr, (uint16_t)sizeof(APP_DATA_HandleTypeDef), (uint16_t *)&flash_copy);
    return (memcmp(&snap, &flash_copy, sizeof(APP_DATA_HandleTypeDef)) == 0);
}

/**
 * @brief  获取掉电记忆的主计数值
 * @param  无
 * @retval 32 位主计数值
 */
uint32_t APP_Data_GetPvdCount(void)
{
    return s_pvd_count;
}

/**
 * @brief  设置主计数值
 * @param  val: 新计数值
 * @retval 无
 */
void APP_Data_SetPvdCount(uint32_t val)
{
    s_pvd_count = val;
}

/**
 * @brief  递增一次主计数值
 * @param  max_val: 最大上限值 (0 表示不封顶)
 * @retval 递增后的计数值
 */
uint32_t APP_Data_IncPvdCount(uint32_t max_val)
{
    uint32_t next = s_pvd_count + 1u;
    if (max_val > 0u && next > max_val) {
        next = 0u;
    }
    s_pvd_count = next;
    return next;
}

/**
 * @brief  获取掉电记忆的辅助 16 位值
 * @param  无
 * @retval 16 位辅助值
 */
uint16_t APP_Data_GetPvdAux(void)
{
    return s_pvd_aux;
}

/**
 * @brief  设置辅助 16 位值
 * @param  val: 辅助 16 位值
 * @retval 无
 */
void APP_Data_SetPvdAux(uint16_t val)
{
    s_pvd_aux = val;
}

/**
 * @brief  立即将当前主计数值与辅助值免擦除追加写入倒数第 2 页
 * @param  无
 * @retval true-写入成功或功能关闭; false-无空槽可写
 */
bool APP_Data_SaveCountNow(void)
{
#if APP_CFG_ENABLE_PVD_COUNT_LOG
    uint32_t cur_cnt = s_pvd_count;
    uint16_t cur_aux = s_pvd_aux;

    if (cur_cnt == s_saved_pvd_count && cur_aux == s_saved_pvd_aux) {
        return true;
    }

    if (s_cnt_next_slot >= APP_CNT_SLOT_MAX) {
        return false;
    }

    APP_CountLogSlot_t rec;
    rec.count_val = cur_cnt;
    rec.aux_val   = cur_aux;
    rec.crc16     = AppData_CalcSlotCrc16(&rec);

    uint32_t addr = MID_FLASH_AddressTransition(APP_FLASH_CNT_PAGE_ID) +
                    (uint32_t)s_cnt_next_slot * (uint32_t)sizeof(APP_CountLogSlot_t);

    MID_FLASH_Unlock();
    MID_FLASH_WrithData(&addr, (uint16_t)sizeof(APP_CountLogSlot_t), (uint16_t *)&rec);
    MID_FLASH_Lock();

    s_cnt_next_slot++;
    s_saved_pvd_count = cur_cnt;
    s_saved_pvd_aux   = cur_aux;
    return true;
#else
    return true;
#endif
}

/**
 * @brief  参数持久化后台守护任务 (每 200ms 轮询脏标记 EEPROMSet 落盘)
 * @param  pvParameters: 未使用
 * @retval 无
 */
void APP_Data_Task(void *pvParameters)
{
    (void)pvParameters;
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();

    for (;;) {
        if (EEPROMSet != 0u) {
            EEPROMSet = 0u;
            (void)APP_Data_Storage();
        }
        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(APP_CFG_DATA_CHECK_PERIOD_MS));
    }
}

#if APP_CFG_ENABLE_PVD_PROTECT
/**
 * @brief  PVD 2.9V 掉电中断回调函数 (最高优先级 0)
 * @param  无
 * @retval 无
 */
void HAL_PWR_PVDCallback(void)
{
    if (!g_sys_ready) {
        return;
    }
    if (__HAL_PWR_GET_FLAG(PWR_FLAG_PVDO) == RESET) {
        return;
    }

    __disable_irq();
    APP_Data_OnPvdLoadShed();

#if APP_CFG_ENABLE_PVD_COUNT_LOG
    (void)APP_Data_SaveCountNow();
#else
    (void)APP_Data_Storage();
#endif

    while (__HAL_PWR_GET_FLAG(PWR_FLAG_PVDO) != RESET) {
    }
    NVIC_SystemReset();
}
#endif
