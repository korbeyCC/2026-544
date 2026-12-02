/**
 * @file    app_Data.c
 * @brief   系统参数持久化存储与 PVD 2.9V 掉电免擦除计数记忆插件实现 (通用模板)
 * @details 实战沉淀的工业级双页隔离与 PVD 抗掉电方案：
 *          1. 倒数第 1 页 (Add_ID=0): 存工艺参数 app_data，带 CRC16 + memcmp 差异比对防磨损 + 回读校验；
 *          2. 倒数第 2 页 (Add_ID=1): 存高频计数日志 (128 槽 × 8 字节免擦除追加)，PVD 掉电仅写 8 字节
 *             (~0.25ms, 0 擦除)，绝不冒擦页中途断电丢全盘参数的风险；
 *          3. 完整补全 __HAL_RCC_PWR_CLK_ENABLE / PWR_PVDLEVEL_7 (2.9V) / EXTI16 清挂起 / PVD_IRQn (prio 0)
 *             及掉电卸载外设钩子 APP_Data_OnPvdLoadShed() 与欠压恢复软复位保护。
 */

#include "app_Data.h"
#include "bsp_FLASH.h"
#include "mid_FLASH.h"
#include "bsp_ws2812.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>
#include <string.h>

#define APP_FLASH_CFG_PAGE_ID       0u      /**< 工艺参数所在扇区索引 (倒数第 1 页) */
#define APP_FLASH_CNT_PAGE_ID       1u      /**< 高频计数日志所在扇区索引 (倒数第 2 页) */
#define APP_CNT_COMPACT_THRESH      120u    /**< 上电稳态触发整页回收的已用槽位阈值 (留足 8 槽余量) */

/**
 * @brief 倒数第 2 页免擦除追加计数槽结构体 (严格 8 字节 = 4 半字, 1KB 页可存 128 条)
 */
typedef struct {
    uint32_t count_val;     /**< 32 位主计数值 (如产量累计计数) */
    uint16_t aux_val;       /**< 16 位辅助记忆值 (可选，不用时固定 0) */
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
 * @brief  通用 Modbus CRC16 校验计算 (多项式 0xA001, 初值 0xFFFF)
 * @param  p  : 待校验字节指针
 * @param  len: 字节长度
 * @retval 16 位 CRC 校验码
 */
static uint16_t AppData_CalcBufCrc16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFFu;

    for (uint16_t pos = 0u; pos < len; pos++) {
        crc ^= (uint16_t)p[pos];
        for (uint8_t i = 0u; i < 8u; i++) {
            if ((crc & 0x0001u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static uint16_t AppData_CalcCrc16(const APP_DATA_HandleTypeDef *cfg)
{
    return AppData_CalcBufCrc16((const uint8_t *)cfg,
                                (uint16_t)offsetof(APP_DATA_HandleTypeDef, crc16));
}

#if APP_CFG_ENABLE_PVD_COUNT_LOG
static uint16_t AppData_CalcSlotCrc16(const APP_CountLogSlot_t *slot)
{
    return AppData_CalcBufCrc16((const uint8_t *)slot,
                                (uint16_t)offsetof(APP_CountLogSlot_t, crc16));
}

static bool AppData_IsSlotErased(const APP_CountLogSlot_t *slot)
{
    return (slot->count_val == 0xFFFFFFFFu &&
            slot->aux_val == 0xFFFFu &&
            slot->crc16 == 0xFFFFu);
}

/**
 * @brief  上电稳态下扫描倒数第 2 页恢复最后一条有效计数，并在将满/脏页时安全擦页整理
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

    /* 上电稳定供电时若本页将满 (>=120 槽) 或存在脏数据，执行一次安全整页回收 */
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
 * @brief  配置并使能硬件 PVD 2.9V 掉电监测中断 (仅在参数与计数页就绪后调用)
 */
static void AppData_EnablePvdProtect(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();

    PWR_PVDTypeDef pvd_cfg;
    pvd_cfg.PVDLevel = PWR_PVDLEVEL_7;          /* ~2.9V: 相比 2.6V 多留 50% 电容余电窗口 */
    pvd_cfg.Mode     = PWR_PVD_MODE_IT_RISING;  /* VDD 跌破 2.9V 时 PVDO 0->1 触发 EXTI16 */
    HAL_PWR_ConfigPVD(&pvd_cfg);
    HAL_PWR_EnablePVD();

    /* 清除上电爬坡可能残留的 EXTI16 挂起位后再开最高优先级 NVIC */
    __HAL_PWR_PVD_EXTI_CLEAR_FLAG();
    HAL_NVIC_SetPriority(PVD_IRQn, 0u, 0u);
    HAL_NVIC_EnableIRQ(PVD_IRQn);
}
#endif

__weak void APP_Data_Clamp(APP_DATA_HandleTypeDef *cfg)
{
    (void)cfg;
}

__weak void APP_Data_OnPvdLoadShed(void)
{
    /* 具体项目可重写此函数：第一时间关断电机 PWM、蜂鸣器、LED、光耦等高耗电外设 */
}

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
    /* 2. 从倒数第 2 页恢复免擦除追加计数值 (满页时在稳态供电下安全回收) */
    AppData_CountPageInit();
#endif

    g_sys_ready = true;

#if APP_CFG_ENABLE_PVD_PROTECT
    /* 3. 数据页全部就绪后再开启硬件 PVD 2.9V 掉电中断，严防上电误写 */
    AppData_EnablePvdProtect();
#endif

    /* 4. 插件自闭环创生参数持久化守护任务 */
    xTaskCreate(APP_Data_Task, "APP_Data", APP_CFG_STACK_DATA, NULL, APP_CFG_PRIO_DATA, NULL);
}

void APP_Data_ResetDefault(void)
{
    memset(&app_data, 0, sizeof(app_data));
    app_data.magic_number   = APP_CFG_DATA_MAGIC_NUMBER;
    app_data.struct_version = APP_CFG_DATA_STRUCT_VERSION;
    app_data.param_1        = 1000u; /* 默认参数 1 */
    app_data.param_2        = 500u;  /* 默认参数 2 */
    app_data.param_3        = 0u;    /* 默认参数 3 */
    app_data.param_4        = 5u;    /* 默认参数 4 */
    app_data.param_5        = 350u;  /* 默认参数 5 */
    app_data.param_6        = 10u;   /* 默认参数 6 */
    app_data.param_7        = 1u;    /* 默认参数 7 */
    app_data.param_8        = 100u;  /* 默认参数 8 */

    (void)APP_Data_Storage();
}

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

    /* 4. 写后回读校验 */
    read_addr = base_addr;
    MID_FLASH_ReadData(&read_addr, (uint16_t)sizeof(APP_DATA_HandleTypeDef), (uint16_t *)&flash_copy);
    return (memcmp(&snap, &flash_copy, sizeof(APP_DATA_HandleTypeDef)) == 0);
}

uint32_t APP_Data_GetPvdCount(void)
{
    return s_pvd_count;
}

void APP_Data_SetPvdCount(uint32_t val)
{
    s_pvd_count = val;
}

uint32_t APP_Data_IncPvdCount(uint32_t max_val)
{
    uint32_t next = s_pvd_count + 1u;
    if (max_val > 0u && next > max_val) {
        next = 0u;
    }
    s_pvd_count = next;
    return next;
}

uint16_t APP_Data_GetPvdAux(void)
{
    return s_pvd_aux;
}

void APP_Data_SetPvdAux(uint16_t val)
{
    s_pvd_aux = val;
}

bool APP_Data_SaveCountNow(void)
{
#if APP_CFG_ENABLE_PVD_COUNT_LOG
    uint32_t cur_cnt = s_pvd_count;
    uint16_t cur_aux = s_pvd_aux;

    /* 数值无变化直接跳过，零 Flash 磨损 */
    if (cur_cnt == s_saved_pvd_count && cur_aux == s_saved_pvd_aux) {
        return true;
    }

    /* 槽位满保护 (正常上电 >=120 槽时已提前整页回收) */
    if (s_cnt_next_slot >= APP_CNT_SLOT_MAX) {
        return false;
    }

    APP_CountLogSlot_t rec;
    rec.count_val = cur_cnt;
    rec.aux_val   = cur_aux;
    rec.crc16     = AppData_CalcSlotCrc16(&rec);

    uint32_t addr = MID_FLASH_AddressTransition(APP_FLASH_CNT_PAGE_ID) +
                    (uint32_t)s_cnt_next_slot * (uint32_t)sizeof(APP_CountLogSlot_t);

    /* 纯半字追加写 8 字节 (~0.25ms, 0 擦除, 不调用 FreeRTOS API) */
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
 * @details 1. 双保险核验 g_sys_ready 与 PVDO；
 *          2. 先调用 APP_Data_OnPvdLoadShed() 卸载高耗电外设把滤波电容余电留给 Flash；
 *          3. 开启双页日志时仅 0.25ms 免擦除追加写入倒数第 2 页 (绝不冒擦页风险破坏参数页)；
 *          4. 原地等待彻底掉电复位，若瞬时欠压后电源恢复则干净软复位重启。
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

    /* 1. 第一时间卸载高耗电外设省电 */
    APP_Data_OnPvdLoadShed();

    /* 2. 掉电紧急落盘 */
#if APP_CFG_ENABLE_PVD_COUNT_LOG
    (void)APP_Data_SaveCountNow();
#else
    (void)APP_Data_Storage();
#endif

    /* 3. 等待彻底掉电复位；若为瞬时欠压后电源恢复则软复位恢复干净运行态 */
    while (__HAL_PWR_GET_FLAG(PWR_FLAG_PVDO) != RESET) {
    }
    NVIC_SystemReset();
}
#endif
