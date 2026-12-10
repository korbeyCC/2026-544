/**
 * @file    bsp_sw6106.c
 * @brief   2026-544 智融 SW6106 充放电与电量管理芯片软件 I2C 驱动实现
 * @details 采用 PB13(推挽输出 SCL) + PB14(推挽低 / 上拉输入模拟 51 准双向口 SDA)，
 *          在无外部上拉电阻条件下稳定工作于 ~16.7kHz，并采用 DWT->CYCCNT 精确延时。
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

/* DWT 周期计数器可用标志与每微秒时钟周期数 */
static bool     s_dwt_ready    = false;
static uint32_t s_cycles_per_us = 72u;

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
        /* 回退方案：72MHz -O1 下约 12 次迭代 ≈ 1us */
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

    /* 释放 SDA (切回内部弱上拉输入)，等待足够上升沿建立时间后采样 ACK */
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

    /* 主机发送 ACK (低) 或 NACK (高) */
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
 * 3. 对外公开驱动 API 实现
 * ============================================================================= */

/**
 * @brief  初始化 SW6106 软件 I2C 引脚 (PB13/PB14)、DWT 微秒延时并执行总线恢复
 * @param  无
 * @retval 无
 */
void BSP_SW6106_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* 初始化 DWT 微秒级精确延时 */
    SwI2c_DelayInit();

    /* PB13 (SCL): 预置高电平并配置为 2MHz 推挽输出 */
    GPIOB->BSRR = GPIO_PIN_13;
    GPIOB->CRH  = (GPIOB->CRH & ~(0x0FUL << 20)) | (0x02UL << 20);

    /* PB14 (SDA): 初始为内部弱上拉输入 (空闲高电平) */
    SW_I2C_SDA_H();

    /* 上电发 9 个时钟脉冲 + STOP 清除可能残留的从机死锁 */
    SwI2c_BusRecover();
}

/**
 * @brief  向 SW6106 写入单个寄存器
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
 * @brief  从 SW6106 读取单个寄存器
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
        /* 重复起始 (Repeated START) 切换为读方向 */
        SwI2c_Start();
        if (SwI2c_WriteByte(BSP_SW6106_I2C_ADDR_R)) {
            *val = SwI2c_ReadByte(false); /* 单字节读回复 NACK 结束 */
            ok   = true;
        }
    }
    SwI2c_Stop();

    return ok;
}

/**
 * @brief  探测 SW6106 是否在线 (发送写地址 0x78 检测 ACK)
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
 * @brief  确保 SW6106 的 PD 总使能 (0x24[3]) 与 PD Sink 使能 (0x5F[1]) 均已打开 (安全读-改-写)
 * @param  无
 * @retval true-已确认使能或补开成功; false-I2C 通信失败
 */
bool BSP_SW6106_EnsurePdSinkEnabled(void)
{
    uint8_t r24 = 0u;
    uint8_t r5f = 0u;

    if (!BSP_SW6106_ReadReg(SW6106_REG_PD_CTRL, &r24) ||
        !BSP_SW6106_ReadReg(SW6106_REG_PD_SINK_CTRL, &r5f)) {
        return false;
    }

    /* 1. 若 0x24[3] (PD 总使能) 为 0，仅置位 Bit[3]，不动其余 OTP/保留位 */
    if ((r24 & (1u << 3)) == 0u) {
        if (!BSP_SW6106_WriteReg(SW6106_REG_PD_CTRL, (uint8_t)(r24 | (1u << 3)))) {
            return false;
        }
    }

    /* 2. 若 0x5F[1] (PD Sink 使能) 为 0，仅保留低 3 位可写区并置位 Bit[1]，不动 Bit[2] 保留位与 Bit[0] */
    if ((r5f & (1u << 1)) == 0u) {
        uint8_t next_5f = (uint8_t)((r5f & 0x07u) | (1u << 1));
        if (!BSP_SW6106_WriteReg(SW6106_REG_PD_SINK_CTRL, next_5f)) {
            return false;
        }
    }

    return true;
}

/**
 * @brief  读取并解析 SW6106 全部关键电池与充电状态寄存器
 * @param  out    : 输出纯业务状态快照结构体指针
 * @param  raw_out: 可选调试用原始寄存器输出指针 (不需要时传 NULL)
 * @retval true-全部寄存器读取成功; false-通信失败
 */
bool BSP_SW6106_ReadAll(BSP_SW6106_Info_t *out, BSP_SW6106_RawRegs_t *raw_out)
{
    if (out == NULL) {
        return false;
    }

    uint8_t r10 = 0u, r11 = 0u, r14 = 0u, r15 = 0u, r16 = 0u;
    uint8_t r17 = 0u, r18 = 0u, r1b = 0u, r1c = 0u, r37 = 0u, r4f = 0u;

    /* 逐项读取核心寄存器；任一帧 NACK 立即退出并标记离线 */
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
        memset(out, 0, sizeof(*out));
        out->online  = false;
        out->soc_pct = 0xFFu;
        if (raw_out != NULL) {
            memset(raw_out, 0, sizeof(*raw_out));
        }
        return false;
    }

    /* 1. 原始 ADC 12-bit 拼接与定点物理量换算 (严格对齐 RegisterList V1.2) */
    uint16_t raw_vbat = (uint16_t)(((uint16_t)(r15 & 0x0Fu) << 8) | r14);
    uint16_t raw_vout = (uint16_t)(((uint16_t)((r15 >> 4) & 0x0Fu) << 8) | r16);
    uint16_t raw_ichg = (uint16_t)(((uint16_t)(r18 & 0x0Fu) << 8) | r17);
    uint16_t raw_ntc  = (uint16_t)(((uint16_t)((r1b >> 4) & 0x0Fu) << 8) | r1c);

    uint16_t vbat_mv = (uint16_t)(((uint32_t)raw_vbat * 12u + 5u) / 10u); /* × 1.2 mV */
    uint16_t vout_mv = (uint16_t)((uint32_t)raw_vout * 4u);               /* × 4.0 mV */
    uint16_t ichg_ma = (uint16_t)(((uint32_t)raw_ichg * 25u + 3u) / 7u);  /* × 25/7 mA */
    uint16_t ntc_mv  = (uint16_t)(((uint32_t)raw_ntc * 11u + 5u) / 10u);  /* × 1.1 mV */

    /* 2. 解析电量、充电、快充与 Type-C 角色 */
    uint8_t soc_pct     = (uint8_t)(r4f & 0x7Fu);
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

    /* 3. 写入纯业务结果快照 */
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

    /* 4. 调试态按需回填原始寄存器快照 (附带读取 0x05 / 0x24 / 0x26 / 0x5D / 0x5E / 0x5F) */
    if (raw_out != NULL) {
        uint8_t r05 = 0u, r24 = 0u, r26 = 0u, r5d = 0u, r5e = 0u, r5f = 0u;
        (void)BSP_SW6106_ReadReg(SW6106_REG_IRQ_EVENT1,   &r05);
        (void)BSP_SW6106_ReadReg(SW6106_REG_PD_CTRL,      &r24);
        (void)BSP_SW6106_ReadReg(SW6106_REG_CHIP_VER,     &r26);
        (void)BSP_SW6106_ReadReg(SW6106_REG_FC_CFG3,      &r5d);
        (void)BSP_SW6106_ReadReg(SW6106_REG_FC_CFG4,      &r5e);
        (void)BSP_SW6106_ReadReg(SW6106_REG_PD_SINK_CTRL, &r5f);
        raw_out->reg_05 = r05;
        raw_out->reg_10 = r10;
        raw_out->reg_11 = r11;
        raw_out->reg_24 = r24;
        raw_out->reg_26 = r26;
        raw_out->reg_37 = r37;
        raw_out->reg_4f = r4f;
        raw_out->reg_5d = r5d;
        raw_out->reg_5e = r5e;
        raw_out->reg_5f = r5f;
    }

    return true;
}

/**
 * @brief  通过 PB12 (SW_KEY_1) 输出高电平脉冲模拟按下 SW6106 按键 (高电平导通 NPN 拉低 KEY)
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
