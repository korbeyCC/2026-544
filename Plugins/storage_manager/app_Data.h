/**
 * @file    app_Data.h
 * @brief   系统参数持久化存储与 PVD 免擦除高频计数记忆插件头文件 (通用模板)
 * @details Flash 双页安全隔离范式：
 *          - 倒数第 1 页 (Add_ID=0, 默认 0x0800FC00): 低频工艺参数 app_data，带 CRC16、限幅、
 *            写前 memcmp 差异比对与写后回读校验，仅在正常供电下由 APP_Data_Task 周期安全落盘；
 *          - 倒数第 2 页 (Add_ID=1, 默认 0x0800F800): 高频计数日志页 (128 槽 × 8 字节免擦除追加)，
 *            PVD 2.9V 掉电中断内先卸载外设负载再仅追加写 8 字节 (~0.25ms，掉电 0 擦除、绝不碰参数页)，
 *            下次正常上电稳态时自动扫描恢复并在槽位将满 (>=120) 时自动整页整理回收。
 */

#ifndef __APP_DATA_H
#define __APP_DATA_H

#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  系统掉电持久化参数结构体 (36 字节 = 18 半字, 严格 4 字节对齐无隐式填充)
 * @note   新项目按需增删字段并递增 APP_CFG_DATA_STRUCT_VERSION，保持 crc16 位于末尾且总长为 4 的倍数
 */
typedef struct {
    uint32_t magic_number;     /**< Offset  0: 校验魔数 (APP_CFG_DATA_MAGIC_NUMBER) */
    uint16_t struct_version;   /**< Offset  4: 数据结构版本 (APP_CFG_DATA_STRUCT_VERSION) */
    uint16_t param_1;          /**< Offset  6: 通用参数 1 (如行程上限/目标值) */
    uint16_t param_2;          /**< Offset  8: 通用参数 2 (如运行速度/时间) */
    uint16_t param_3;          /**< Offset 10: 通用参数 3 (如极性方向/模式) */
    uint16_t param_4;          /**< Offset 12: 通用参数 4 (如保护差值/回差) */
    uint16_t param_5;          /**< Offset 14: 通用参数 5 */
    uint16_t param_6;          /**< Offset 16: 通用参数 6 */
    uint16_t param_7;          /**< Offset 18: 通用参数 7 */
    uint16_t param_8;          /**< Offset 20: 通用参数 8 */
    uint16_t reserved[6];      /**< Offset 22: 预留扩展槽位 (确保总大小 36 字节 4 字节对齐) */
    uint16_t crc16;            /**< Offset 34: 结构体校验码 (不含本字段, 总计 36 字节) */
} APP_DATA_HandleTypeDef;

extern APP_DATA_HandleTypeDef app_data;
extern volatile uint8_t       EEPROMSet;
extern volatile bool          g_sys_ready;

/* =============================================================================
 * 1. 参数持久化核心接口 (倒数第 1 页)
 * ============================================================================= */

/**
 * @brief  初始化存储管理插件 (装载参数页 + 恢复计数日志页 + 使能 2.9V PVD + 创生 200ms 守护任务)
 */
void APP_Data_Init(void);

/**
 * @brief  对参数结构体执行合法上下限钳位 (__weak 钩子，具体项目可重写覆盖)
 * @param  cfg: 参数结构体指针
 */
void APP_Data_Clamp(APP_DATA_HandleTypeDef *cfg);

/**
 * @brief  将当前 app_data 写入 Flash 倒数第 1 页 (带限幅、CRC16、差异比对与写后回读校验)
 * @retval true-落盘成功或数据无变化跳过擦写, false-校验失败
 */
bool APP_Data_Storage(void);

/**
 * @brief  恢复出厂默认参数并立即落盘
 */
void APP_Data_ResetDefault(void);

/**
 * @brief  参数持久化后台守护任务 (每 200ms 轮询脏标记 EEPROMSet 落盘)
 * @param  pvParameters: 未使用
 */
void APP_Data_Task(void *pvParameters);

/**
 * @brief  PVD 掉电瞬间高耗电外设紧急卸载钩子 (__weak，具体项目重写以切断电机/蜂鸣/LED 省电)
 */
void APP_Data_OnPvdLoadShed(void);

/* =============================================================================
 * 2. 高频计数值免擦除追加存储接口 (倒数第 2 页, PVD 掉电 0.25ms 落盘)
 * ============================================================================= */

/**
 * @brief  获取掉电记忆的主计数值 (32 位无符号，如产量累计计数)
 */
uint32_t APP_Data_GetPvdCount(void);

/**
 * @brief  设置主计数值 (仅更新 RAM，掉电时由 PVD 免擦除追加落盘)
 * @param  val: 新计数值
 */
void APP_Data_SetPvdCount(uint32_t val);

/**
 * @brief  递增一次主计数值 (超过 max_val 自动清零循环; max_val=0 表示不封顶)
 * @param  max_val: 最大上限值 (如 999999)
 * @retval 递增后的计数值
 */
uint32_t APP_Data_IncPvdCount(uint32_t max_val);

/**
 * @brief  获取掉电记忆的辅助 16 位值 (可选，如批次/工位状态)
 */
uint16_t APP_Data_GetPvdAux(void);

/**
 * @brief  设置辅助 16 位值 (仅更新 RAM，与主计数值同槽写入)
 * @param  val: 辅助 16 位值
 */
void APP_Data_SetPvdAux(uint16_t val);

/**
 * @brief  立即将当前主计数值与辅助值免擦除追加写入倒数第 2 页 (~0.25ms, 无变化不写)
 * @retval true-写入成功或数值无变化, false-无空槽可写
 */
bool APP_Data_SaveCountNow(void);

/**
 * @brief  标记参数数据为脏状态，通知后台守护任务按周期落盘
 */
#define APP_Data_SetDirty() do { EEPROMSet = 1u; } while (0)

#ifdef __cplusplus
}
#endif

#endif /* __APP_DATA_H */
