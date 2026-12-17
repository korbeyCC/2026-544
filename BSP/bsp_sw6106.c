/**
 * @file    bsp_sw6106.c
 * @brief   2026-544 智融电源管理芯片 (SW6106 / SW6201S 双芯片自动兼容) 软件 I2C 驱动实现
 * @details 采用 PB13(推挽输出 SCL) + PB14(推挽低 / 上拉输入模拟 51 准双向口 SDA)，
 *          同时兼容 V1.1 无外部上拉与 V1.3 外部 10K 上拉；上电通过只读版本寄存器
 *          自动区分 SW6106 与 SW6201S，分别走独立寄存器与多路复用 ADC 读取流程。
 */

#include "bsp_sw6106.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* =============================================================================
 * 1. PB13 / PB14 51 准双向口风格软件 I2C 寄存器宏定义
 *    注：PB13 位于 GPIOB->CRH[23:20]，PB14 位于 GPIOB->CRH[27:24]
 *        0x2 = 2MHz 推挽输出 (CNF=00, MODE=10)
 *        0x8 = 上下拉输入   (CNF=10, MODE=00)，配合 BSRR 置 1 启用内部 ~40kΩ 上拉
 * ============================================================================= */
#define SW_I2C_SCL_H()      (GPIOB->BSRR = GPIO_PIN_13)
#define SW_I2C_SCL_L()      (GPIOB->BRR  = GPIO_PIN_13)

#define SW_I2C_SDA_L()      do { \
                                GPIOB->BRR = GPIO_PIN_14; \
                                GPIOB->CRH = (GPIOB->CRH & ~(0x0FUL << 24)) | (0x02UL << 24); \
                            } while (0)

#define SW_I2C_SDA_H()      do { \
                                GPIOB->CRH = (GPIOB->CRH & ~(0x0FUL << 24)) | (0x08UL << 24); \
                                GPIOB->BSRR = GPIO_PIN_14; \
                            } while (0)

#define SW_I2C_SDA_READ()   (((GPIOB->IDR & GPIO_PIN_14) != 0u) ? 1u : 0u)

/* SW6201S 切换 ADC 通道后的稳定建立延时 (us) */
#define SW6201S_ADC_SETTLE_US   200u

/* DWT 周期计数器状态与已识别的电源芯片型号缓存 */
static bool            s_dwt_ready     = false;
static uint32_t        s_cycles_per_us = 72u;
static BSP_PMIC_Chip_t s_chip_model    = BSP_PMIC_CHIP_UNKNOWN;

/* =============================================================================
 * 2. 精确微秒延时与软件 I2C 底层原语
 * ============================================================================= */

/**
 * @brief  初始化 Cortex-M3 DWT->CYCCNT 周期计数器并自检是否正常递增
 * @param  无
 * @retval 无
 */
static void SwI2c_DelayInit(void)
{
    s_cycles_per_us = (SystemCoreClock >= 1000000u) ? (SystemCoreClock / 1000000u) : 72u;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT       = 0u;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;

    uint32_t t0 = DWT->CYCCNT;
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    s_dwt_ready = (DWT->CYCCNT != t0);
}

/**
 * @brief  微秒级阻塞延时 (优先使用 DWT->CYCCNT，不可用时自动回退校准空循环)
 * @param  us: 延时微秒数
 * @retval 无
 */
static void SwI2c_DelayUs(uint32_t us)
{
    if (us == 0u) {
        return;
    }

    if (s_dwt_ready) {
        uint32_t start = DWT->CYCCNT;
        uint32_t ticks = us * s_cycles_per_us;
        while ((uint32_t)(DWT->CYCCNT - start) < ticks) {
        }
    } else {
        volatile uint32_t loops = us * (s_cycles_per_us / 6u);
        while (loops-- > 0u) {
            __NOP();
        }
    }
}

/**
 * @brief  发送 I2C 起始条件 (SCL 高期间 SDA 产生下降沿)
 * @param  无
 * @retval 无
 */
static void SwI2c_Start(void)
{
    SW_I2C_SDA_H();
    SW_I2C_SCL_H();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    SW_I2C_SDA_L();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    SW_I2C_SCL_L();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
}

/**
 * @brief  发送 I2C 停止条件 (SCL 高期间 SDA 产生上升沿)
 * @param  无
 * @retval 无
 */
static void SwI2c_Stop(void)
{
    SW_I2C_SDA_L();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    SW_I2C_SCL_H();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    SW_I2C_SDA_H();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
}

/**
 * @brief  通过软件 I2C 发送 1 字节并采样从机 ACK (高位先发)
 * @param  byte: 待发送字节
 * @retval true-收到从机低电平 ACK; false-从机 NACK
 */
static bool SwI2c_WriteByte(uint8_t byte)
{
    for (uint8_t mask = 0x80u; mask != 0u; mask >>= 1) {
        if ((byte & mask) != 0u) {
            SW_I2C_SDA_H();
        } else {
            SW_I2C_SDA_L();
        }
        SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
        SW_I2C_SCL_H();
        SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
        SW_I2C_SCL_L();
    }

    /* 释放 SDA (切回内部上拉输入)，等待上升沿建立后采样 ACK */
    SW_I2C_SDA_H();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    SW_I2C_SCL_H();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    uint8_t ack_bit = SW_I2C_SDA_READ();
    SW_I2C_SCL_L();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);

    return (ack_bit == 0u);
}

/**
 * @brief  通过软件 I2C 接收 1 字节并回复主机 ACK/NACK (高位先收)
 * @param  send_ack: true-回复 ACK (继续读); false-回复 NACK (最后一字节)
 * @retval 接收到的 8 位数据
 */
static uint8_t SwI2c_ReadByte(bool send_ack)
{
    uint8_t val = 0u;

    SW_I2C_SDA_H();
    for (uint8_t i = 0u; i < 8u; i++) {
        SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
        SW_I2C_SCL_H();
        SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
        val <<= 1;
        if (SW_I2C_SDA_READ() != 0u) {
            val |= 0x01u;
        }
        SW_I2C_SCL_L();
    }

    if (send_ack) {
        SW_I2C_SDA_L();
    } else {
        SW_I2C_SDA_H();
    }
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    SW_I2C_SCL_H();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    SW_I2C_SCL_L();
    SW_I2C_SDA_H();
    SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);

    return val;
}

/**
 * @brief  执行 9 个 SCL 时钟脉冲 + STOP，解除调试复位导致的从机拉死 SDA 总线死锁
 * @param  无
 * @retval 无
 */
static void SwI2c_BusRecover(void)
{
    SW_I2C_SDA_H();
    for (uint8_t i = 0u; i < 9u; i++) {
        SW_I2C_SCL_H();
        SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
        SW_I2C_SCL_L();
        SwI2c_DelayUs(BSP_SW6106_I2C_HALF_US);
    }
    SwI2c_Stop();
}

/* =============================================================================
 * 3. 双芯片独立读取与解析实现 (SW6106 / SW6201S)
 * ============================================================================= */

/**
 * @brief  将离线失败结果填充至输出快照
 * @param  out    : 纯业务状态输出指针
 * @param  raw_out: 调试寄存器输出指针 (可为 NULL)
 * @retval 无
 */
static void Pmic_FillOffline(BSP_SW6106_Info_t *out, BSP_SW6106_RawRegs_t *raw_out)
{
    memset(out, 0, sizeof(*out));
    out->online  = false;
    out->soc_pct = 0xFFu;
    if (raw_out != NULL) {
        memset(raw_out, 0, sizeof(*raw_out));
    }
}

/**
 * @brief  SW6106 专用读取解析 (独立 ADC 寄存器 0x14~0x1C + 电量 0x4F)
 * @param  out    : 纯业务状态输出指针
 * @param  raw_out: 调试寄存器输出指针 (可为 NULL)
 * @retval true-读取成功; false-通信失败
 */
static bool Sw6106_ReadAll(BSP_SW6106_Info_t *out, BSP_SW6106_RawRegs_t *raw_out)
{
    uint8_t r10 = 0u, r11 = 0u, r14 = 0u, r15 = 0u, r16 = 0u;
    uint8_t r17 = 0u, r18 = 0u, r1b = 0u, r1c = 0u, r37 = 0u, r4f = 0u;

    if (!BSP_SW6106_ReadReg(SW6106_REG_FC_IND,          &r10) ||
        !BSP_SW6106_ReadReg(SW6106_REG_SYS_STATUS,      &r11) ||
        !BSP_SW6106_ReadReg(SW6106_REG_ADC_VBAT_L,      &r14) ||
        !BSP_SW6106_ReadReg(SW6106_REG_ADC_VBAT_VOUT_H, &r15) ||
        !BSP_SW6106_ReadReg(SW6106_REG_ADC_VOUT_L,      &r16) ||
        !BSP_SW6106_ReadReg(SW6106_REG_ADC_ICHG_L,      &r17) ||
        !BSP_SW6106_ReadReg(SW6106_REG_ADC_ICUR_H,      &r18) ||
        !BSP_SW6106_ReadReg(SW6106_REG_ADC_TEMP_NTC_H,  &r1b) ||
        !BSP_SW6106_ReadReg(SW6106_REG_ADC_NTC_L,       &r1c) ||
        !BSP_SW6106_ReadReg(SW6106_REG_TYPEC_STATUS,    &r37) ||
        !BSP_SW6106_ReadReg(SW6106_REG_SOC_PCT,         &r4f)) {
        Pmic_FillOffline(out, raw_out);
        return false;
    }

    uint16_t raw_vbat = (uint16_t)(((uint16_t)(r15 & 0x0Fu) << 8) | r14);
    uint16_t raw_vout = (uint16_t)(((uint16_t)((r15 >> 4) & 0x0Fu) << 8) | r16);
    uint16_t raw_ichg = (uint16_t)(((uint16_t)(r18 & 0x0Fu) << 8) | r17);
    uint16_t raw_ntc  = (uint16_t)(((uint16_t)((r1b >> 4) & 0x0Fu) << 8) | r1c);

    uint16_t vbat_mv = (uint16_t)(((uint32_t)raw_vbat * 12u + 5u) / 10u); /* × 1.2 mV */
    uint16_t vout_mv = (uint16_t)((uint32_t)raw_vout * 4u);               /* × 4.0 mV */
    uint16_t ichg_ma = (uint16_t)(((uint32_t)raw_ichg * 25u + 3u) / 7u);  /* × 25/7 mA */
    uint16_t ntc_mv  = (uint16_t)(((uint32_t)raw_ntc * 11u + 5u) / 10u);  /* × 1.1 mV */

    uint8_t soc_pct = (uint8_t)(r4f & 0x7Fu);
    if (soc_pct > 100u) {
        soc_pct = 100u;
    }
    uint8_t is_charging = ((r11 & (1u << 4)) != 0u) ? 1u : 0u;
    uint8_t fc_type     = (uint8_t)((r10 >> 4) & 0x03u);
    uint8_t role_raw    = (uint8_t)((r37 >> 2) & 0x03u);
    uint8_t role        = (role_raw == 1u) ? (uint8_t)BSP_SW6106_ROLE_SINK
                        : ((role_raw == 2u) ? (uint8_t)BSP_SW6106_ROLE_SOURCE
                                            : (uint8_t)BSP_SW6106_ROLE_NONE);

    uint8_t chg_state = (uint8_t)BSP_SW6106_CHG_NONE;
    if (is_charging != 0u) {
        chg_state = (fc_type == 1u || fc_type == 2u)
                        ? (uint8_t)BSP_SW6106_CHG_FAST
                        : (uint8_t)BSP_SW6106_CHG_NORMAL;
    } else if (role == (uint8_t)BSP_SW6106_ROLE_SINK && soc_pct >= 100u) {
        chg_state = (uint8_t)BSP_SW6106_CHG_FULL;
    }

    out->online        = true;
    out->soc_pct       = soc_pct;
    out->chg_state     = chg_state;
    out->typec_role    = role;
    out->fast_chg_type = fc_type;
    out->is_charging   = is_charging;
    out->vbat_mv       = vbat_mv;
    out->vout_mv       = vout_mv;
    out->ichg_ma       = ichg_ma;
    out->ntc_mv        = ntc_mv;

    if (raw_out != NULL) {
        uint8_t r05 = 0u, r24 = 0u, r26 = 0u, r5f = 0u;
        (void)BSP_SW6106_ReadReg(SW6106_REG_IRQ_EVENT1,   &r05);
        (void)BSP_SW6106_ReadReg(SW6106_REG_PD_CTRL,      &r24);
        (void)BSP_SW6106_ReadReg(SW6106_REG_CHIP_VER,     &r26);
        (void)BSP_SW6106_ReadReg(SW6106_REG_PD_SINK_CTRL, &r5f);
        raw_out->chip_model  = (uint8_t)BSP_PMIC_CHIP_SW6106;
        raw_out->chip_ver    = (uint8_t)(r26 & 0x07u);
        raw_out->reg_fault   = r05;
        raw_out->reg_fc      = r10;
        raw_out->reg_sys     = r11;
        raw_out->reg_typec   = r37;
        raw_out->reg_soc     = r4f;
        raw_out->reg_cfg_a   = r24;
        raw_out->reg_cfg_b   = r5f;
        raw_out->reg_ntc_cfg = 0u;
    }

    return true;
}

/**
 * @brief  SW6201S 多路复用 ADC 单通道读取 (写 0x12 选道 -> 稳定延时 -> 读 0x13/0x14 拼 12-bit)
 * @param  ch     : 通道号 (0=VBAT, 1=VOUT, 3=NTC, 4=ICharge)
 * @param  raw_out: 输出 12-bit 原始 ADC 值指针
 * @retval true-读取成功; false-通信失败
 */
static bool Sw6201s_ReadAdcChannel(uint8_t ch, uint16_t *raw_out)
{
    uint8_t hi = 0u;
    uint8_t lo = 0u;

    if (!BSP_SW6106_WriteReg(SW6201S_REG_ADC_CFG, (uint8_t)(ch & 0x07u))) {
        return false;
    }
    SwI2c_DelayUs(SW6201S_ADC_SETTLE_US);

    if (!BSP_SW6106_ReadReg(SW6201S_REG_ADC_DATA_H, &hi) ||
        !BSP_SW6106_ReadReg(SW6201S_REG_ADC_DATA_L, &lo)) {
        return false;
    }

    *raw_out = (uint16_t)(((uint16_t)hi << 4) | (lo & 0x0Fu));
    return true;
}

/**
 * @brief  SW6201S 专用读取解析 (多路复用 ADC 0x12~0x14 + 电量 0x7E + 系统态 0x0C + 快充 0x0F)
 * @param  out    : 纯业务状态输出指针
 * @param  raw_out: 调试寄存器输出指针 (可为 NULL)
 * @retval true-读取成功; false-通信失败
 */
static bool Sw6201s_ReadAll(BSP_SW6106_Info_t *out, BSP_SW6106_RawRegs_t *raw_out)
{
    uint8_t  r0c = 0u, r0f = 0u, r29 = 0u, r48 = 0u, r7e = 0u;
    uint16_t raw_vbat = 0u, raw_vout = 0u, raw_ntc = 0u, raw_ichg = 0u;

    if (!BSP_SW6106_ReadReg(SW6201S_REG_SYS_STATUS,   &r0c) ||
        !BSP_SW6106_ReadReg(SW6201S_REG_FC_IND,       &r0f) ||
        !BSP_SW6106_ReadReg(SW6201S_REG_TYPEC_STATUS, &r29) ||
        !BSP_SW6106_ReadReg(SW6201S_REG_NTC_CFG1,     &r48) ||
        !BSP_SW6106_ReadReg(SW6201S_REG_SOC_PCT,      &r7e) ||
        !Sw6201s_ReadAdcChannel(0u, &raw_vbat) ||
        !Sw6201s_ReadAdcChannel(1u, &raw_vout) ||
        !Sw6201s_ReadAdcChannel(3u, &raw_ntc)  ||
        !Sw6201s_ReadAdcChannel(4u, &raw_ichg)) {
        Pmic_FillOffline(out, raw_out);
        return false;
    }

    /* 1. 定点物理量换算 (严格对齐 SW6201S 寄存器手册 V1.2.0) */
    uint16_t vbat_mv = (uint16_t)(((uint32_t)raw_vbat * 12u + 5u) / 10u); /* × 1.2 mV */
    uint16_t vout_mv = (uint16_t)((uint32_t)raw_vout * 4u);               /* × 4.0 mV */
    uint16_t ichg_ma = (uint16_t)(((uint32_t)raw_ichg * 25u + 5u) / 11u); /* × 25/11 mA */
    /* Reg0x48[0]: 1=40uA (1.1mV/LSB), 0=80uA (2.2mV/LSB) */
    uint32_t ntc_mul = ((r48 & 0x01u) != 0u) ? 11u : 22u;
    uint16_t ntc_mv  = (uint16_t)(((uint32_t)raw_ntc * ntc_mul + 5u) / 10u);

    /* 2. 解析电量、充电状态、快充协议与 Type-C 角色 */
    uint8_t soc_pct = (uint8_t)(r7e & 0x7Fu);
    if (soc_pct > 100u) {
        soc_pct = 100u;
    }
    uint8_t is_charging = ((r0c & (1u << 7)) != 0u) ? 1u : 0u;
    uint8_t sink_fc_raw = (uint8_t)((r0f >> 4) & 0x07u);
    uint8_t fc_type     = (sink_fc_raw == 0u) ? 0u : ((sink_fc_raw == 1u) ? 1u : 2u);
    uint8_t role_raw    = (uint8_t)(r29 & 0x03u);
    uint8_t role        = (role_raw == 1u) ? (uint8_t)BSP_SW6106_ROLE_SINK
                        : ((role_raw == 2u) ? (uint8_t)BSP_SW6106_ROLE_SOURCE
                                            : (uint8_t)BSP_SW6106_ROLE_NONE);

    uint8_t chg_state = (uint8_t)BSP_SW6106_CHG_NONE;
    if (is_charging != 0u) {
        chg_state = (fc_type != 0u)
                        ? (uint8_t)BSP_SW6106_CHG_FAST
                        : (uint8_t)BSP_SW6106_CHG_NORMAL;
    } else if (role == (uint8_t)BSP_SW6106_ROLE_SINK && soc_pct >= 100u) {
        chg_state = (uint8_t)BSP_SW6106_CHG_FULL;
    }

    out->online        = true;
    out->soc_pct       = soc_pct;
    out->chg_state     = chg_state;
    out->typec_role    = role;
    out->fast_chg_type = fc_type;
    out->is_charging   = is_charging;
    out->vbat_mv       = vbat_mv;
    out->vout_mv       = vout_mv;
    out->ichg_ma       = ichg_ma;
    out->ntc_mv        = ntc_mv;

    if (raw_out != NULL) {
        uint8_t r0b = 0u, r1b = 0u, r1c = 0u, r57 = 0u;
        (void)BSP_SW6106_ReadReg(SW6201S_REG_SYS_FAULT0, &r0b);
        (void)BSP_SW6106_ReadReg(SW6201S_REG_FC_CFG1,    &r1b);
        (void)BSP_SW6106_ReadReg(SW6201S_REG_FC_CFG2,    &r1c);
        (void)BSP_SW6106_ReadReg(SW6201S_REG_CHIP_VER,   &r57);
        raw_out->chip_model  = (uint8_t)BSP_PMIC_CHIP_SW6201S;
        raw_out->chip_ver    = (uint8_t)(r57 & 0x07u);
        raw_out->reg_fault   = r0b;
        raw_out->reg_fc      = r0f;
        raw_out->reg_sys     = r0c;
        raw_out->reg_typec   = r29;
        raw_out->reg_soc     = r7e;
        raw_out->reg_cfg_a   = r1b;
        raw_out->reg_cfg_b   = r1c;
        raw_out->reg_ntc_cfg = r48;
    }

    return true;
}

/* =============================================================================
 * 4. 对外公开驱动 API 实现
 * ============================================================================= */

/**
 * @brief  初始化软件 I2C 引脚 (PB13/PB14)、DWT 微秒延时并执行总线恢复
 * @param  无
 * @retval 无
 */
void BSP_SW6106_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();

    SwI2c_DelayInit();

    /* PB13 (SCL): 预置高电平并配置为 2MHz 推挽输出 */
    GPIOB->BSRR = GPIO_PIN_13;
    GPIOB->CRH  = (GPIOB->CRH & ~(0x0FUL << 20)) | (0x02UL << 20);

    /* PB14 (SDA): 初始为内部上拉输入 (空闲高电平，兼容无外部上拉与外部 10K 上拉) */
    SW_I2C_SDA_H();

    /* 上电发 9 个时钟脉冲 + STOP 清除可能残留的从机死锁 */
    SwI2c_BusRecover();

    s_chip_model = BSP_PMIC_CHIP_UNKNOWN;
}

/**
 * @brief  向电源芯片写入单个寄存器
 * @param  reg: 寄存器地址
 * @param  val: 待写入字节
 * @retval true-写入成功; false-通信失败
 */
bool BSP_SW6106_WriteReg(uint8_t reg, uint8_t val)
{
    bool ok = false;

    SwI2c_Start();
    if (SwI2c_WriteByte(BSP_SW6106_I2C_ADDR_W) &&
        SwI2c_WriteByte(reg) &&
        SwI2c_WriteByte(val)) {
        ok = true;
    }
    SwI2c_Stop();

    return ok;
}

/**
 * @brief  从电源芯片读取单个寄存器
 * @param  reg: 寄存器地址
 * @param  val: 输出读取字节指针
 * @retval true-读取成功; false-通信失败
 */
bool BSP_SW6106_ReadReg(uint8_t reg, uint8_t *val)
{
    if (val == NULL) {
        return false;
    }

    bool ok = false;

    SwI2c_Start();
    if (SwI2c_WriteByte(BSP_SW6106_I2C_ADDR_W) &&
        SwI2c_WriteByte(reg)) {
        SwI2c_Start();
        if (SwI2c_WriteByte(BSP_SW6106_I2C_ADDR_R)) {
            *val = SwI2c_ReadByte(false);
            ok   = true;
        }
    }
    SwI2c_Stop();

    return ok;
}

/**
 * @brief  探测电源芯片是否在线 (发送写地址 0x78 检测 ACK)
 * @param  无
 * @retval true-芯片在线; false-无响应
 */
bool BSP_SW6106_Probe(void)
{
    SwI2c_Start();
    bool ack = SwI2c_WriteByte(BSP_SW6106_I2C_ADDR_W);
    SwI2c_Stop();
    return ack;
}

/**
 * @brief  自动探测或按 APP_CFG_PMIC_MODEL 锁定当前电源芯片型号 (SW6106 / SW6201S)
 * @param  无
 * @retval 识别到的芯片型号 (离线返回 BSP_PMIC_CHIP_UNKNOWN)
 */
BSP_PMIC_Chip_t BSP_SW6106_DetectChip(void)
{
#if (APP_CFG_PMIC_MODEL == 1u)
    uint8_t r26 = 0u;
    if (!BSP_SW6106_ReadReg(SW6106_REG_CHIP_VER, &r26)) {
        return BSP_PMIC_CHIP_UNKNOWN;
    }
    s_chip_model = BSP_PMIC_CHIP_SW6106;
    return s_chip_model;
#elif (APP_CFG_PMIC_MODEL == 2u)
    uint8_t r57 = 0u;
    if (!BSP_SW6106_ReadReg(SW6201S_REG_CHIP_VER, &r57)) {
        return BSP_PMIC_CHIP_UNKNOWN;
    }
    s_chip_model = BSP_PMIC_CHIP_SW6201S;
    return s_chip_model;
#else
    /* 纯只读多特征交叉判别，不写任何寄存器，零副作用：
     * - SW6201S: 0x57[2:0] 非零 (V1.2=0x02), 0x26 未定义 (=0x00), 0x28 高 4 位固定 0x6 (默认 0x61)
     * - SW6106 : 0x26[2:0] 非零 (V6=0x06),   0x57 未定义 (=0x00), 0x28 未定义 (=0x00) */
    uint8_t r26 = 0u, r57 = 0u, r28 = 0u;
    if (!BSP_SW6106_ReadReg(SW6106_REG_CHIP_VER,  &r26) ||
        !BSP_SW6106_ReadReg(SW6201S_REG_CHIP_VER, &r57) ||
        !BSP_SW6106_ReadReg(SW6201S_REG_TYPEC_CFG, &r28)) {
        return BSP_PMIC_CHIP_UNKNOWN;
    }

    uint8_t v26 = (uint8_t)(r26 & 0x07u);
    uint8_t v57 = (uint8_t)(r57 & 0x07u);

    if ((v57 != 0u && v26 == 0u) || ((r28 & 0xF0u) == 0x60u && v26 == 0u)) {
        s_chip_model = BSP_PMIC_CHIP_SW6201S;
    } else if (v26 != 0u && v57 == 0u) {
        s_chip_model = BSP_PMIC_CHIP_SW6106;
    } else if ((r28 & 0xF0u) == 0x60u) {
        s_chip_model = BSP_PMIC_CHIP_SW6201S;
    } else {
        /* 极端老版兜底默认按 SW6106 解析 */
        s_chip_model = BSP_PMIC_CHIP_SW6106;
    }
    return s_chip_model;
#endif
}

/**
 * @brief  获取当前已缓存的电源芯片型号
 * @param  无
 * @retval BSP_PMIC_Chip_t
 */
BSP_PMIC_Chip_t BSP_SW6106_GetChipModel(void)
{
    return s_chip_model;
}

/**
 * @brief  复位已识别的芯片型号缓存 (离线后调用以便下次重连重新探测)
 * @param  无
 * @retval 无
 */
void BSP_SW6106_ResetChipDetect(void)
{
    s_chip_model = BSP_PMIC_CHIP_UNKNOWN;
}

/**
 * @brief  针对 SW6106 补开 PD 总使能 (0x24[3]) 与 PD Sink (0x5F[1])；SW6201S 默认已开直接跳过
 * @param  无
 * @retval true-已确认或无需修改; false-I2C 通信失败
 */
bool BSP_SW6106_EnsurePdSinkEnabled(void)
{
    if (s_chip_model == BSP_PMIC_CHIP_UNKNOWN) {
        if (BSP_SW6106_DetectChip() == BSP_PMIC_CHIP_UNKNOWN) {
            return false;
        }
    }

    /* SW6201S 出厂默认 0x1B[3]=0 (C 口输入快充使能) 且 0x1C[4]=0 (PD Sink 使能)，禁止写 0x24/0x5F */
    if (s_chip_model == BSP_PMIC_CHIP_SW6201S) {
        return true;
    }

    uint8_t r24 = 0u;
    uint8_t r5f = 0u;
    if (!BSP_SW6106_ReadReg(SW6106_REG_PD_CTRL, &r24) ||
        !BSP_SW6106_ReadReg(SW6106_REG_PD_SINK_CTRL, &r5f)) {
        return false;
    }

    if ((r24 & (1u << 3)) == 0u) {
        if (!BSP_SW6106_WriteReg(SW6106_REG_PD_CTRL, (uint8_t)(r24 | (1u << 3)))) {
            return false;
        }
    }

    if ((r5f & (1u << 1)) == 0u) {
        uint8_t next_5f = (uint8_t)((r5f & 0x07u) | (1u << 1));
        if (!BSP_SW6106_WriteReg(SW6106_REG_PD_SINK_CTRL, next_5f)) {
            return false;
        }
    }

    return true;
}

/**
 * @brief  自动按识别到的芯片型号 (SW6106 / SW6201S) 读取并解析全部电池与充电状态
 * @param  out    : 输出纯业务状态快照结构体指针
 * @param  raw_out: 可选调试用原始寄存器输出指针 (不需要时传 NULL)
 * @retval true-全部寄存器读取成功; false-通信失败
 */
bool BSP_SW6106_ReadAll(BSP_SW6106_Info_t *out, BSP_SW6106_RawRegs_t *raw_out)
{
    if (out == NULL) {
        return false;
    }

    if (s_chip_model == BSP_PMIC_CHIP_UNKNOWN) {
        if (BSP_SW6106_DetectChip() == BSP_PMIC_CHIP_UNKNOWN) {
            Pmic_FillOffline(out, raw_out);
            return false;
        }
    }

    if (s_chip_model == BSP_PMIC_CHIP_SW6201S) {
        return Sw6201s_ReadAll(out, raw_out);
    }
    return Sw6106_ReadAll(out, raw_out);
}

/**
 * @brief  通过 PB12 (SW_KEY_1) 输出高电平脉冲模拟按下芯片 KEY 引脚 (高电平导通 NPN 拉低 KEY)
 * @param  pulse_ms: 高电平持续时长 (ms)
 * @retval 无
 */
void BSP_SW6106_KeyPulse(uint16_t pulse_ms)
{
    if (pulse_ms == 0u) {
        return;
    }

    HAL_GPIO_WritePin(BSP_SW_KEY_PORT, BSP_SW_KEY_PIN, GPIO_PIN_SET);
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        vTaskDelay(pdMS_TO_TICKS(pulse_ms));
    } else {
        HAL_Delay(pulse_ms);
    }
    HAL_GPIO_WritePin(BSP_SW_KEY_PORT, BSP_SW_KEY_PIN, GPIO_PIN_RESET);
}
