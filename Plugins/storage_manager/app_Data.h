/**
 * @file    app_Data.h
 * @brief   2026-544 系统参数持久化存储管理插件头文件
 * @details Flash 安全存储架构：
 *          - 倒数第 1 页 (Add_ID=0, 0x0800FC00): 持久化保存 10 路光区压感校准参数
 *            (APP_FSR_ChConfig_t[10]) 与 5 项压感交互调参 (对应协议 0x30 / 0x31)；
 *          - 带 Modbus CRC16 校验、字段合法性兜底钳位、写前 memcmp 差异比对防磨损、
 *            擦页前 WS2812B DMA 空闲锁定防花屏及写后回读校验。
 */

#ifndef __APP_DATA_H
#define __APP_DATA_H

#include "app_cfg.h"
#include "app_fsr.h"
#include "app_sphere_cfg.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. 持久化参数结构体定义
 * ============================================================================= */

/**
 * @brief  2026-544 系统掉电持久化参数结构体 (108 字节 = 54 半字, 严格 4 字节对齐无隐式填充)
 * @note   若后续增删字段请同步递增 app_cfg.h 中的 APP_CFG_DATA_STRUCT_VERSION，
 *         保持 crc16 位于末尾且总长度为 4 的倍数。
 */
typedef struct {
    uint32_t magic_number;                         /**<   0: 校验魔数 (APP_CFG_DATA_MAGIC_NUMBER) */
    uint16_t struct_version;                       /**<   4: 数据结构版本 (APP_CFG_DATA_STRUCT_VERSION) */
    uint16_t press_active_th;                      /**<   6: 有效按下门限 (‰, 1~500, 默认 20) */
    uint16_t ripple_delta_th;                      /**<   8: 新涟漪触发增量 (‰, 1~500, 默认 20) */
    uint16_t unlock_remain_pm;                     /**<  10: 回退解锁剩余比例 (‰, 50~900, 默认 300) */
    uint16_t ripple_guard_ms;                      /**<  12: 全局涟漪保护时长 (ms, 0~2000, 默认 200) */
    uint16_t whiten_coeff_pm;                      /**<  14: 局部泛白倍率 (‰, 0~5000, 默认 3000) */
    APP_FSR_ChConfig_t zone_cfg[APP_FSR_CH_COUNT]; /**<  16: 10 路光区压感校准配置 (10 × 8B = 80B) */
    uint16_t reserved[5];                          /**<  96: 末尾预留扩展槽位 (10B, 固定 0) */
    uint16_t crc16;                                /**< 106: 前 106 字节 Modbus CRC16 (总计 108 字节) */
} APP_DATA_HandleTypeDef;

extern APP_DATA_HandleTypeDef app_data;
extern volatile uint8_t EEPROMSet;
extern volatile bool g_sys_ready;

/* =============================================================================
 * 2. 参数持久化核心接口 (倒数第 1 页)
 * ============================================================================= */

/**
 * @brief  初始化存储管理插件 (装载 Flash 末页参数、校验恢复并创建 200ms 落盘守护任务)
 * @param  无
 * @retval 无
 */
void APP_Data_Init(void);

/**
 * @brief  对参数结构体执行合法上下限钳位与保留位清零 (确保字段安全与 memcmp 确定性)
 * @param  cfg: 待校验限幅的参数结构体指针
 * @retval 无
 */
void APP_Data_Clamp(APP_DATA_HandleTypeDef *cfg);

/**
 * @brief  将当前 app_data 写入 Flash 倒数第 1 页 (带限幅、CRC16、差异比对、WS2812B 锁定与回读校验)
 * @param  无
 * @retval true-落盘成功或数据无变化跳过擦写; false-写后回读校验失败
 */
bool APP_Data_Storage(void);

/**
 * @brief  恢复全部参数为出厂默认值 (重置 10 路光区与 5 项交互调参) 并立即落盘
 * @param  无
 * @retval 无
 */
void APP_Data_ResetDefault(void);

/**
 * @brief  仅将 5 项压感交互调参恢复为出厂默认值并同步至运行态 (保留 10 路光区标定)
 * @param  save_flash: true-立即落盘至 Flash; false-仅更新 RAM
 * @retval true-执行成功 (若 save_flash=true 则代表落盘校验通过); false-Flash 写入失败
 */
bool APP_Data_ResetTuningDefault(bool save_flash);

/**
 * @brief  将 app_data 中的 10 路光区配置与 5 项交互调参同步应用至运行态全局变量
 * @param  无
 * @retval 无
 */
void APP_Data_ApplyToRuntime(void);

/**
 * @brief  将运行态 g_fsr_cfg[10] 与 g_light_tuning 的 5 项交互调参回写至 app_data (落盘前调用)
 * @param  无
 * @retval 无
 */
void APP_Data_SyncFromRuntime(void);

/**
 * @brief  参数持久化后台守护任务 (每 200ms 轮询脏标记 EEPROMSet 安全落盘)
 * @param  pvParameters: 任务创建透传参数 (未使用)
 * @retval 无
 */
void APP_Data_Task(void *pvParameters);

/**
 * @brief  PVD 掉电瞬间高耗电外设紧急卸载钩子 (__weak，具体项目可按需重写)
 * @param  无
 * @retval 无
 */
void APP_Data_OnPvdLoadShed(void);

/* =============================================================================
 * 3. 高频计数值免擦除追加存储接口 (倒数第 2 页, 本项目默认关闭，保留模板兼容)
 * ============================================================================= */

/**
 * @brief  获取掉电记忆的主计数值
 * @param  无
 * @retval 32 位主计数值
 */
uint32_t APP_Data_GetPvdCount(void);

/**
 * @brief  设置主计数值 (仅更新 RAM)
 * @param  val: 新计数值
 * @retval 无
 */
void APP_Data_SetPvdCount(uint32_t val);

/**
 * @brief  递增一次主计数值
 * @param  max_val: 最大上限值 (0 表示不封顶)
 * @retval 递增后的计数值
 */
uint32_t APP_Data_IncPvdCount(uint32_t max_val);

/**
 * @brief  获取掉电记忆的辅助 16 位值
 * @param  无
 * @retval 16 位辅助值
 */
uint16_t APP_Data_GetPvdAux(void);

/**
 * @brief  设置辅助 16 位值 (仅更新 RAM)
 * @param  val: 辅助 16 位值
 * @retval 无
 */
void APP_Data_SetPvdAux(uint16_t val);

/**
 * @brief  立即将当前主计数值与辅助值免擦除追加写入倒数第 2 页
 * @param  无
 * @retval true-写入成功或功能关闭; false-无空槽可写
 */
bool APP_Data_SaveCountNow(void);

/**
 * @brief  标记参数数据为脏状态，通知后台守护任务按周期落盘
 */
#define APP_Data_SetDirty() \
    do {                    \
        EEPROMSet = 1u;     \
    } while (0)

#ifdef __cplusplus
}
#endif

#endif /* __APP_DATA_H */
