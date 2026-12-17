/**
 * @file    bsp_sw6106.h
 * @brief   2026-544 智融电源管理芯片 (SW6106 / SW6201S 双芯片自动兼容) 软件 I2C 驱动接口
 * @details 硬件与兼容设计要点：
 *          1. 引脚映射：PB13 = SCL (推挽输出)、PB14 = SDA (推挽低 + 上拉输入模拟 51 准双向口)、
 *             PB12 = SW_KEY (高电平导通 NPN 拉低芯片 KEY)、PB15 = IRQ (中断输入)；
 *          2. 双芯片统一物理层：SW6106 与 SW6201S 均为 LED4/I2C 接地进 I2C 模式，7 位地址同为 0x3C
 *             (写 0x78 / 读 0x79)；V1.1 无外部上拉与 V1.3 外部 10K 上拉均无缝兼容；
 *          3. 自动识别机制：默认 APP_CFG_PMIC_MODEL == 0 时，上电通过无副作用只读寄存器
 *             (SW6201S: 0x57/0x28 vs SW6106: 0x26) 自动判别型号，并按各自寄存器表与 ADC 机制解析：
 *             - SW6106 : 独立只读 ADC 寄存器 (0x14~0x1C), 电量 0x4F, 系统态 0x11, 快充 0x10；
 *             - SW6201S: 多路复用通道 ADC (写 0x12 选道 -> 读 0x13/0x14), 电量 0x7E, 系统态 0x0C, 快充 0x0F。
 */

#ifndef __BSP_SW6106_H
#define __BSP_SW6106_H

#include "bsp_main.h"
#include "bsp_GPIO.h"
#include "app_cfg.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 1. I2C 地址、时序与双芯片核心寄存器地址定义
 * ============================================================================= */
#define BSP_SW6106_I2C_ADDR_7BIT    0x3Cu /* 7 位从机地址 (SW6106 / SW6201S 相同) */
#define BSP_SW6106_I2C_ADDR_W       0x78u /* 8 位写地址 (0x3C << 1) */
#define BSP_SW6106_I2C_ADDR_R       0x79u /* 8 位读地址 ((0x3C << 1) | 1) */

/* 模拟 I2C 半周期延时 (us)：兼顾 V1.1 内部弱上拉 (~16.7kHz) 与 V1.3 外部 10K 上拉 */
#define BSP_SW6106_I2C_HALF_US      30u

/* ---------------- SW6106 专属寄存器 (RegisterList V1.2) ---------------- */
#define SW6106_REG_IRQ_EVENT1       0x05u /* 中断事件指示 1 (过压/过温/NTC/短路标志) */
#define SW6106_REG_FC_IND           0x10u /* 快充协议指示: Bit[5:4] 0=无, 1=PD, 2=高压/FCP/AFC */
#define SW6106_REG_SYS_STATUS       0x11u /* 系统状态: Bit[4]=Charger, Bit[2]=Type-C 通路 */
#define SW6106_REG_ADC_VBAT_L       0x14u /* ADC 电池电压低 8 位 (1.2mV/LSB) */
#define SW6106_REG_ADC_VBAT_VOUT_H  0x15u /* Bit[7:4]=VOUT 高 4 位, Bit[3:0]=VBAT 高 4 位 */
#define SW6106_REG_ADC_VOUT_L       0x16u /* ADC VOUT 电压低 8 位 (4mV/LSB) */
#define SW6106_REG_ADC_ICHG_L       0x17u /* ADC 充电电流低 8 位 (25/7 mA/LSB) */
#define SW6106_REG_ADC_ICUR_H       0x18u /* Bit[3:0]=充电电流高 4 位 */
#define SW6106_REG_ADC_TEMP_NTC_H   0x1Bu /* Bit[7:4]=NTC 电压高 4 位 */
#define SW6106_REG_ADC_NTC_L        0x1Cu /* ADC NTC 电压低 8 位 (1.1mV/LSB) */
#define SW6106_REG_PD_CTRL          0x24u /* PD 协议控制: Bit[3]=PD 总使能 (1=使能) */
#define SW6106_REG_CHIP_VER         0x26u /* 芯片版本号: Bit[2:0] (V6 应为 0x06) */
#define SW6106_REG_TYPEC_STATUS     0x37u /* Type-C 连接状态: Bit[3:2] 1=Sink, 2=Source */
#define SW6106_REG_SOC_PCT          0x4Fu /* 最终电量百分比: Bit[6:0] (0 ~ 100%) */
#define SW6106_REG_FC_CFG3          0x5Du /* 快充配置 3: Bit[0]=PD Source 使能 */
#define SW6106_REG_FC_CFG4          0x5Eu /* 快充配置 4: Bit[7]=FCP Sink, Bit[6]=AFC Sink */
#define SW6106_REG_PD_SINK_CTRL     0x5Fu /* PD Sink 控制: Bit[1]=PD Sink 使能 (1=使能) */

/* ---------------- SW6201S 专属寄存器 (寄存器手册 V1.2.0) ---------------- */
#define SW6201S_REG_SYS_FAULT0      0x0Bu /* 系统异常事件指示 0 (过压/欠压/过温/短路) */
#define SW6201S_REG_SYS_STATUS      0x0Cu /* 系统状态: Bit[7]=充电开, Bit[6]=放电开, Bit[2]=C口通路 */
#define SW6201S_REG_FC_IND          0x0Fu /* 快充协议指示: Bit[6:4] 0=无, 1=PD, 4~7=AFC/FCP/SCP/PE */
#define SW6201S_REG_ADC_CFG         0x12u /* ADC 通道选择: 0=VBAT, 1=VOUT, 2=TDie, 3=NTC, 4=IChg, 5=IDis */
#define SW6201S_REG_ADC_DATA_H      0x13u /* ADC 数据高 8 位: adc_data[11:4] */
#define SW6201S_REG_ADC_DATA_L      0x14u /* ADC 数据低 4 位: Bit[3:0] = adc_data[3:0] */
#define SW6201S_REG_FC_CFG1         0x1Bu /* 快充配置 1: Bit[3]=C口输入快充 (0=使能, 1=禁用) */
#define SW6201S_REG_FC_CFG2         0x1Cu /* 快充配置 2: Bit[4]=PD Sink 使能 (0=使能, 1=禁用) */
#define SW6201S_REG_TYPEC_CFG       0x28u /* Type-C 配置 (默认 0x61, 高 4 位固定 0x6) */
#define SW6201S_REG_TYPEC_STATUS    0x29u /* Type-C 角色指示: Bit[1:0] 1=Sink, 2=Source */
#define SW6201S_REG_NTC_CFG1        0x48u /* NTC 配置 1: Bit[0] 0=80uA(2.2mV/LSB), 1=40uA(1.1mV/LSB) */
#define SW6201S_REG_CHIP_VER        0x57u /* 芯片版本: Bit[2:0] (V1.2 默认 0x02) */
#define SW6201S_REG_SOC_RAW         0x72u /* 最终电量: Bit[6:0] (1%/step) */
#define SW6201S_REG_SOC_PCT         0x7Eu /* 最终处理电量 (手册推荐): Bit[6:0] (0 ~ 100%) */

/* =============================================================================
 * 2. 芯片型号、充电状态与信息快照结构体
 * ============================================================================= */

/**
 * @brief 已识别的电源管理芯片型号枚举
 */
typedef enum {
    BSP_PMIC_CHIP_UNKNOWN = 0u, /* 尚未识别或芯片离线 */
    BSP_PMIC_CHIP_SW6106  = 1u, /* 智融 SW6106 */
    BSP_PMIC_CHIP_SW6201S = 2u  /* 智融 SW6201S */
} BSP_PMIC_Chip_t;

/**
 * @brief 充电状态枚举 (与蓝牙协议 0x02 字段完全对齐)
 */
typedef enum {
    BSP_SW6106_CHG_NONE   = 0u, /* 未充电 / 电池供电 */
    BSP_SW6106_CHG_NORMAL = 1u, /* 充电中 (5V 普通充电) */
    BSP_SW6106_CHG_FAST   = 2u, /* 快充中 (PD / 高压 / FCP / AFC / SCP) */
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
 * @brief 电池与充电纯业务数据快照 (SW6106 / SW6201S 统一输出格式，零调试冗余字段)
 */
typedef struct {
    bool     online;        /* true=I2C 通信正常在线; false=离线或无 ACK */
    uint8_t  soc_pct;       /* 电量百分比 (0 ~ 100; 离线时固定 0xFF) */
    uint8_t  chg_state;     /* 充电状态 (BSP_SW6106_ChgState_t) */
    uint8_t  typec_role;    /* Type-C 端口角色 (BSP_SW6106_Role_t) */
    uint8_t  fast_chg_type; /* 统一快充类型 (0=无, 1=PD, 2=其他高压快充) */
    uint8_t  is_charging;   /* 1=正在充电, 0=未充电 */
    uint16_t vbat_mv;       /* 电池电压 (mV) */
    uint16_t vout_mv;       /* 端口电压 VOUT (mV) */
    uint16_t ichg_ma;       /* 充电电流 ICharge (mA) */
    uint16_t ntc_mv;        /* NTC 采样电压 (mV, 备用直接透传给 APP 换算) */
} BSP_SW6106_Info_t;

/**
 * @brief 调试用原始寄存器统一快照 (仅调试态按需回填，发布态传 NULL 零开销)
 * @note  各字段按 chip_model 对应映射：
 *        - SW6106 (1): fault=0x05, fc=0x10, sys=0x11, typec=0x37, soc=0x4F, cfg_a=0x24, cfg_b=0x5F
 *        - SW6201S(2): fault=0x0B, fc=0x0F, sys=0x0C, typec=0x29, soc=0x7E, cfg_a=0x1B, cfg_b=0x1C, ntc_cfg=0x48
 */
typedef struct {
    uint8_t chip_model;  /* 当前识别到的型号: 1=SW6106, 2=SW6201S */
    uint8_t chip_ver;    /* 芯片版本号: SW6106=0x26[2:0], SW6201S=0x57[2:0] */
    uint8_t reg_fault;   /* 异常标志: SW6106=0x05, SW6201S=0x0B */
    uint8_t reg_fc;      /* 快充指示: SW6106=0x10, SW6201S=0x0F */
    uint8_t reg_sys;     /* 系统状态: SW6106=0x11, SW6201S=0x0C */
    uint8_t reg_typec;   /* Type-C 态: SW6106=0x37, SW6201S=0x29 */
    uint8_t reg_soc;     /* 电量原值: SW6106=0x4F, SW6201S=0x7E */
    uint8_t reg_cfg_a;   /* 快充配置 A: SW6106=0x24, SW6201S=0x1B */
    uint8_t reg_cfg_b;   /* 快充配置 B: SW6106=0x5F, SW6201S=0x1C */
    uint8_t reg_ntc_cfg; /* NTC 配置: SW6201S=0x48 (Bit0 决定 2.2/1.1mV), SW6106=0 */
} BSP_SW6106_RawRegs_t;

/* =============================================================================
 * 3. 导出驱动接口
 * ============================================================================= */

/**
 * @brief  初始化软件 I2C 引脚 (PB13/PB14)、DWT 微秒延时并执行 9 脉冲总线恢复
 * @param  无
 * @retval 无
 */
void BSP_SW6106_Init(void);

/**
 * @brief  向电源芯片写入单个寄存器
 * @param  reg: 寄存器地址
 * @param  val: 待写入字节
 * @retval true-写入成功 (全程收到 ACK); false-无应答失败
 */
bool BSP_SW6106_WriteReg(uint8_t reg, uint8_t val);

/**
 * @brief  从电源芯片读取单个寄存器
 * @param  reg: 寄存器地址
 * @param  val: 输出读取字节指针
 * @retval true-读取成功; false-无应答失败
 */
bool BSP_SW6106_ReadReg(uint8_t reg, uint8_t *val);

/**
 * @brief  探测电源芯片是否在线 (发送地址 0x78 检测 ACK)
 * @param  无
 * @retval true-芯片在线响应 ACK; false-无响应
 */
bool BSP_SW6106_Probe(void);

/**
 * @brief  自动探测或按 APP_CFG_PMIC_MODEL 锁定当前电源芯片型号 (SW6106 / SW6201S)
 * @param  无
 * @retval 识别到的芯片型号 (离线时返回 BSP_PMIC_CHIP_UNKNOWN)
 */
BSP_PMIC_Chip_t BSP_SW6106_DetectChip(void);

/**
 * @brief  获取当前已缓存的电源芯片型号
 * @param  无
 * @retval BSP_PMIC_Chip_t
 */
BSP_PMIC_Chip_t BSP_SW6106_GetChipModel(void);

/**
 * @brief  复位已识别的芯片型号缓存 (芯片离线后调用，下次重连自动重新探测)
 * @param  无
 * @retval 无
 */
void BSP_SW6106_ResetChipDetect(void);

/**
 * @brief  针对 SW6106 补开 PD 总使能 (0x24[3]) 与 PD Sink (0x5F[1])；SW6201S 默认已开直接跳过
 * @param  无
 * @retval true-已确认或无需修改; false-I2C 通信失败
 */
bool BSP_SW6106_EnsurePdSinkEnabled(void);

/**
 * @brief  自动按识别到的芯片型号 (SW6106 / SW6201S) 读取并解析全部电池与充电状态
 * @param  out    : 输出纯业务状态快照结构体指针
 * @param  raw_out: 可选调试用原始寄存器输出指针 (不需要时传 NULL 零额外 I2C 开销)
 * @retval true-全部寄存器读取成功; false-通信失败 (out->online 置 false)
 */
bool BSP_SW6106_ReadAll(BSP_SW6106_Info_t *out, BSP_SW6106_RawRegs_t *raw_out);

/**
 * @brief  通过 PB12 (SW_KEY_1) 输出指定脉宽的高电平脉冲模拟按下芯片 KEY 引脚
 * @param  pulse_ms: 高电平持续时间 (毫秒，短按唤醒推荐 80 ~ 150ms)
 * @retval 无
 */
void BSP_SW6106_KeyPulse(uint16_t pulse_ms);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_SW6106_H */
