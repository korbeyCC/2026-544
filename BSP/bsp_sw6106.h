/**
 * @file    bsp_sw6106.h
 * @brief   2026-544 智融 SW6106 充放电与电量管理芯片软件 I2C 驱动接口
 * @details 硬件与时序要点：
 *          1. 引脚映射：PB13 = SCL (推挽输出)、PB14 = SDA (推挽低 + 上拉输入模拟 51 准双向口)、
 *             PB12 = SW_KEY (高电平导通 NPN 拉低芯片 KEY)、PB15 = IRQ (预留中断输入)；
 *          2. 硬件前提：SW6106 Pin24 (LED4/I2C) 接地进入 I2C 模式，7 位从机地址 0x3C (写 0x78 / 读 0x79)；
 *          3. 速率适配：无外部上拉电阻时依靠 MCU ~40kΩ 内部弱上拉，默认半周期 30us (~16.7kHz)，
 *             采用 Cortex-M3 DWT->CYCCNT 精确微秒延时 (若不可用自动回退软延时)，并内置 9-clock 死锁恢复；
 *             后续硬件补焊 4.7K 上拉电阻后，可将 BSP_SW6106_I2C_HALF_US 缩至 4~5us 提速至 ~100kHz。
 */

#ifndef __BSP_SW6106_H
#define __BSP_SW6106_H

#include "bsp_main.h"
#include "bsp_GPIO.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. I2C 地址、时序与核心寄存器地址定义 (依据 SW6106 RegisterList V1.2)
 * ============================================================================= */
#define BSP_SW6106_I2C_ADDR_7BIT    0x3Cu /* 7 位从机地址 */
#define BSP_SW6106_I2C_ADDR_W       0x78u /* 8 位写地址 (0x3C << 1) */
#define BSP_SW6106_I2C_ADDR_R       0x79u /* 8 位读地址 ((0x3C << 1) | 1) */

/* 模拟 I2C 半周期延时 (us)：无外部上拉用 30us (~16.7kHz)；有 4.7K 上拉可降至 4~5us */
#define BSP_SW6106_I2C_HALF_US      30u

/* 关键只读状态与 ADC 寄存器地址 */
#define SW6106_REG_IRQ_EVENT1       0x05u /* 中断事件指示 1 (过压/过温/NTC/短路等保护标志) */
#define SW6106_REG_FC_IND           0x10u /* 快充协议指示: Bit[5:4] 0=无, 1=PD, 2=高压/FCP/AFC */
#define SW6106_REG_SYS_STATUS       0x11u /* 系统状态: Bit[4]=Charger, Bit[2]=Type-C 通路 */
#define SW6106_REG_ADC_VBAT_L       0x14u /* ADC 电池电压低 8 位 (1.2mV/LSB) */
#define SW6106_REG_ADC_VBAT_VOUT_H  0x15u /* Bit[7:4]=VOUT 高 4 位, Bit[3:0]=VBAT 高 4 位 */
#define SW6106_REG_ADC_VOUT_L       0x16u /* ADC VOUT 电压低 8 位 (4mV/LSB) */
#define SW6106_REG_ADC_ICHG_L       0x17u /* ADC 充电电流低 8 位 (25/7 mA/LSB) */
#define SW6106_REG_ADC_ICUR_H       0x18u /* Bit[3:0]=充电电流高 4 位 */
#define SW6106_REG_ADC_TEMP_NTC_H   0x1Bu /* Bit[7:4]=NTC 电压高 4 位 */
#define SW6106_REG_ADC_NTC_L        0x1Cu /* ADC NTC 电压低 8 位 (1.1mV/LSB) */
#define SW6106_REG_PD_CTRL          0x24u /* PD 协议控制: Bit[3]=PD 总使能 */
#define SW6106_REG_CHIP_VER         0x26u /* 芯片版本号: Bit[2:0] (V6 芯片应为 0x06) */
#define SW6106_REG_TYPEC_STATUS     0x37u /* Type-C 连接状态: Bit[3:2] 1=Sink, 2=Source */
#define SW6106_REG_SOC_PCT          0x4Fu /* 最终电量百分比: Bit[6:0] (0 ~ 100%) */
#define SW6106_REG_FC_CFG3          0x5Du /* 快充配置 3: Bit[0]=PD Source 使能 */
#define SW6106_REG_FC_CFG4          0x5Eu /* 快充配置 4: Bit[7]=FCP Sink, Bit[6]=AFC Sink */
#define SW6106_REG_PD_SINK_CTRL     0x5Fu /* PD Sink 控制: Bit[1]=PD Sink 使能, Bit[7:5]=细分快充指示 */

/* =============================================================================
 * 2. 充电状态与信息快照结构体
 * ============================================================================= */

/**
 * @brief 充电状态枚举 (与蓝牙协议 0x02 字段完全对齐)
 */
typedef enum {
    BSP_SW6106_CHG_NONE   = 0u, /* 未充电 / 电池供电 */
    BSP_SW6106_CHG_NORMAL = 1u, /* 充电中 (5V 普通充电) */
    BSP_SW6106_CHG_FAST   = 2u, /* 快充中 (PD / 高压 / FCP / AFC) */
    BSP_SW6106_CHG_FULL   = 3u  /* 已充满 (Sink 在位且电量 100% 停充) */
} BSP_SW6106_ChgState_t;

/**
 * @brief Type-C 端口角色枚举 (与蓝牙协议 0x02 字段完全对齐)
 */
typedef enum {
    BSP_SW6106_ROLE_NONE   = 0u, /* 未连接 */
    BSP_SW6106_ROLE_SINK   = 1u, /* 受电 (已接充电器) */
    BSP_SW6106_ROLE_SOURCE = 2u  /* 对外供电 */
} BSP_SW6106_Role_t;

/**
 * @brief SW6106 电池与充电纯业务数据快照 (零调试冗余字段)
 */
typedef struct {
    bool     online;        /* true=I2C 通信正常在线; false=离线或无 ACK */
    uint8_t  soc_pct;       /* 电量百分比 (0 ~ 100; 离线时固定 0xFF) */
    uint8_t  chg_state;     /* 充电状态 (BSP_SW6106_ChgState_t) */
    uint8_t  typec_role;    /* Type-C 端口角色 (BSP_SW6106_Role_t) */
    uint8_t  fast_chg_type; /* 原始快充类型 (0=无, 1=PD, 2=高压/FCP/AFC) */
    uint8_t  is_charging;   /* 1=正在充电 (0x11[4]), 0=未充电 */
    uint16_t vbat_mv;       /* 电池电压 (mV) */
    uint16_t vout_mv;       /* 端口电压 VOUT (mV) */
    uint16_t ichg_ma;       /* 充电电流 ICharge (mA) */
    uint16_t ntc_mv;        /* NTC 采样电压 (mV, 备用直接透传给 APP 换算) */
} BSP_SW6106_Info_t;

/**
 * @brief SW6106 调试用原始寄存器快照 (仅调试态按需回填，发布态传 NULL 零开销)
 */
typedef struct {
    uint8_t reg_05; /* 0x05 中断事件指示 1 (过压/过温/NTC/短路标志) */
    uint8_t reg_10; /* 0x10 快充协议指示 */
    uint8_t reg_11; /* 0x11 系统状态 */
    uint8_t reg_24; /* 0x24 快充设置 1 (Bit[3]=PD 总使能) */
    uint8_t reg_26; /* 0x26 芯片版本号 (Bit[2:0], V6 应为 0x06) */
    uint8_t reg_37; /* 0x37 Type-C 连接与广播电流指示 */
    uint8_t reg_4f; /* 0x4F 电量百分比 */
    uint8_t reg_5d; /* 0x5D 快充配置 3 (Bit[0]=PD Source 使能) */
    uint8_t reg_5e; /* 0x5E 快充配置 4 (Bit[7]=FCP Sink, Bit[6]=AFC Sink) */
    uint8_t reg_5f; /* 0x5F 快充配置 5 (Bit[1]=PD Sink 使能) */
} BSP_SW6106_RawRegs_t;

/* =============================================================================
 * 3. 导出驱动接口
 * ============================================================================= */

/**
 * @brief  初始化 SW6106 软件 I2C 引脚 (PB13/PB14)、DWT 微秒延时并执行 9 脉冲总线恢复
 * @param  无
 * @retval 无
 */
void BSP_SW6106_Init(void);

/**
 * @brief  向 SW6106 写入单个寄存器
 * @param  reg: 寄存器地址
 * @param  val: 待写入字节
 * @retval true-写入成功 (全程收到 ACK); false-无应答失败
 */
bool BSP_SW6106_WriteReg(uint8_t reg, uint8_t val);

/**
 * @brief  从 SW6106 读取单个寄存器
 * @param  reg: 寄存器地址
 * @param  val: 输出读取字节指针
 * @retval true-读取成功; false-无应答失败
 */
bool BSP_SW6106_ReadReg(uint8_t reg, uint8_t *val);

/**
 * @brief  探测 SW6106 是否在线 (发送地址 0x78 检测 ACK)
 * @param  无
 * @retval true-芯片在线响应 ACK; false-无响应
 */
bool BSP_SW6106_Probe(void);

/**
 * @brief  确保 SW6106 的 PD 总使能 (0x24[3]) 与 PD Sink 使能 (0x5F[1]) 均已打开 (安全读-改-写)
 * @param  无
 * @retval true-已确认使能或补开成功; false-I2C 通信失败
 */
bool BSP_SW6106_EnsurePdSinkEnabled(void);

/**
 * @brief  读取并解析 SW6106 全部关键电池与充电状态寄存器
 * @param  out    : 输出纯业务状态快照结构体指针
 * @param  raw_out: 可选调试用原始寄存器输出指针 (不需要时传 NULL 零额外 I2C 开销)
 * @retval true-全部寄存器读取成功; false-通信失败 (out->online 置 false)
 */
bool BSP_SW6106_ReadAll(BSP_SW6106_Info_t *out, BSP_SW6106_RawRegs_t *raw_out);

/**
 * @brief  通过 PB12 (SW_KEY_1) 输出指定脉宽的高电平脉冲模拟按下 SW6106 按键
 * @param  pulse_ms: 高电平持续时间 (毫秒，短按唤醒推荐 80 ~ 150ms)
 * @retval 无
 */
void BSP_SW6106_KeyPulse(uint16_t pulse_ms);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_SW6106_H */
