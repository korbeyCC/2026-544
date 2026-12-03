/**
 * @file    bsp_fsr_adc.c
 * @brief   2026-544 10 路薄膜压感多路复用 (双 XL14051BDR) 与 ADC1_IN4 (PA4) 驱动实现
 */

#include "bsp_fsr_adc.h"
#include "bsp_GPIO.h"

/* =============================================================================
 * 1. 10 路多路开关硬件真值表 (按物理接插件 IN1 Pin 2 ~ Pin 11 升序映射为 ch 0 ~ 9)
 * ============================================================================= */
typedef struct {
    uint8_t chip_idx; /* 0 = 选通 31_1 (PB4=0, PA11=1); 1 = 选通 31_2 (PB4=1, PA11=0) */
    uint8_t addr_c;   /* PA12 (C, MSB) */
    uint8_t addr_b;   /* PA15 (B) */
    uint8_t addr_a;   /* PB3  (A, LSB) */
    uint8_t in1_pin;  /* 对应板载 IN1 (ZH1.5-11P) 物理针脚号 (ch + 2) */
} Bsp_FsrMuxEntry_t;

static const Bsp_FsrMuxEntry_t s_mux_table[BSP_FSR_CH_COUNT] = {
    /* ch 0: IN1 Pin 2  -> 31_2 CH6 */ { 1u, 1u, 1u, 0u, 2u  },
    /* ch 1: IN1 Pin 3  -> 31_2 CH4 */ { 1u, 1u, 0u, 0u, 3u  },
    /* ch 2: IN1 Pin 4  -> 31_1 CH3 */ { 0u, 0u, 1u, 1u, 4u  },
    /* ch 3: IN1 Pin 5  -> 31_1 CH0 */ { 0u, 0u, 0u, 0u, 5u  },
    /* ch 4: IN1 Pin 6  -> 31_1 CH1 */ { 0u, 0u, 0u, 1u, 6u  },
    /* ch 5: IN1 Pin 7  -> 31_1 CH2 */ { 0u, 0u, 1u, 0u, 7u  },
    /* ch 6: IN1 Pin 8  -> 31_1 CH5 */ { 0u, 1u, 0u, 1u, 8u  },
    /* ch 7: IN1 Pin 9  -> 31_1 CH7 */ { 0u, 1u, 1u, 1u, 9u  },
    /* ch 8: IN1 Pin 10 -> 31_1 CH6 */ { 0u, 1u, 1u, 0u, 10u },
    /* ch 9: IN1 Pin 11 -> 31_1 CH4 */ { 0u, 1u, 0u, 0u, 11u },
};

/* ADC1 HAL 句柄 */
static ADC_HandleTypeDef s_hadc1;

/* =============================================================================
 * 2. 内部辅助函数
 * ============================================================================= */

/**
 * @brief  执行一次单点软件触发 ADC1 转换并读取 12 位结果
 * @param  无
 * @retval 12 位 ADC 码值 (0 ~ 4095); 转换超时返回 0
 */
static uint16_t FsrAdc_ReadOnce(void)
{
    uint16_t val = 0u;

    if (HAL_ADC_Start(&s_hadc1) == HAL_OK) {
        if (HAL_ADC_PollForConversion(&s_hadc1, 2u) == HAL_OK) {
            val = (uint16_t)HAL_ADC_GetValue(&s_hadc1);
        }
        (void)HAL_ADC_Stop(&s_hadc1);
    }
    return val;
}

/* =============================================================================
 * 3. 对外公开驱动 API 实现
 * ============================================================================= */

/**
 * @brief  初始化 ADC1_IN4 (PA4, 12MHz 时钟 + 硬件自校准) 并确保 10 路多路开关初始全断开
 * @param  无
 * @retval 无
 */
void BSP_FSR_ADC_Init(void)
{
    RCC_PeriphCLKInitTypeDef periph_clk = { 0 };
    GPIO_InitTypeDef         gpio_init  = { 0 };
    ADC_ChannelConfTypeDef   ch_cfg     = { 0 };

    /* 1. 先断开两片多路复用开关，防止上电瞬态串扰 */
    BSP_FSR_MuxDisableAll();

    /* 2. 配置 ADC 时钟为 PCLK2 / 6 = 72MHz / 6 = 12MHz (严格 <= 14MHz 规范) */
    periph_clk.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    periph_clk.AdcClockSelection    = RCC_ADCPCLK2_DIV6;
    (void)HAL_RCCEx_PeriphCLKConfig(&periph_clk);

    /* 3. 开启 GPIOA 与 ADC1 时钟，配置 PA4 为纯模拟输入 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    gpio_init.Pin  = GPIO_PIN_4;
    gpio_init.Mode = GPIO_MODE_ANALOG;
    gpio_init.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    /* 4. 配置 ADC1 单通道单次软件触发模式 */
    s_hadc1.Instance                   = ADC1;
    s_hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    s_hadc1.Init.ContinuousConvMode    = DISABLE;
    s_hadc1.Init.DiscontinuousConvMode = DISABLE;
    s_hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    s_hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    s_hadc1.Init.NbrOfConversion       = 1u;
    (void)HAL_ADC_Init(&s_hadc1);

    /* 5. 配置规则通道 ADC1_IN4 (PA4)，71.5 周期采样时间 (~7us/次) 兼顾精度与速度 */
    ch_cfg.Channel      = ADC_CHANNEL_4;
    ch_cfg.Rank         = ADC_REGULAR_RANK_1;
    ch_cfg.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
    (void)HAL_ADC_ConfigChannel(&s_hadc1, &ch_cfg);

    /* 6. 执行片内 ADC 硬件自校准，消除零点偏置误差 */
    (void)HAL_ADCEx_Calibration_Start(&s_hadc1);
}

/**
 * @brief  断开两片 XL14051BDR 的全部通道 (PB4=1 且 PA11=1)
 * @param  无
 * @retval 无
 */
void BSP_FSR_MuxDisableAll(void)
{
    HAL_GPIO_WritePin(BSP_MUX_INH1_PORT, BSP_MUX_INH1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BSP_MUX_INH2_PORT, BSP_MUX_INH2_PIN, GPIO_PIN_SET);
}

/**
 * @brief  按硬件真值表以先断后通顺序选通指定压感通道 (0 ~ 9)
 * @param  ch: 逻辑压感通道号 (0 ~ 9)
 * @retval true-选通成功; false-通道号越界 (已安全全断开)
 */
bool BSP_FSR_MuxSelect(uint8_t ch)
{
    /* 1. 先断开两片开关 (Break-Before-Make) */
    BSP_FSR_MuxDisableAll();

    if (ch >= BSP_FSR_CH_COUNT) {
        return false;
    }

    const Bsp_FsrMuxEntry_t *e = &s_mux_table[ch];

    /* 2. 更新公共三位地址线 C(PA12) / B(PA15) / A(PB3) */
    HAL_GPIO_WritePin(BSP_MUX_C_PORT, BSP_MUX_C_PIN, (e->addr_c != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BSP_MUX_B_PORT, BSP_MUX_B_PIN, (e->addr_b != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BSP_MUX_A_PORT, BSP_MUX_A_PIN, (e->addr_a != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* 3. 互斥拉低目标芯片的 INH 使能脚 */
    if (e->chip_idx == 0u) {
        HAL_GPIO_WritePin(BSP_MUX_INH1_PORT, BSP_MUX_INH1_PIN, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(BSP_MUX_INH2_PORT, BSP_MUX_INH2_PIN, GPIO_PIN_RESET);
    }

    return true;
}

/**
 * @brief  对当前已稳定选通的通道执行 ADC1_IN4 多次采样均值滤波 (自动丢弃首采)
 * @param  sample_cnt: 有效累加采样次数 (1 ~ 16，推荐 4 次)
 * @retval 12 位 ADC 均值 (0 ~ 4095)
 */
uint16_t BSP_FSR_ADC_ReadAvg(uint8_t sample_cnt)
{
    uint32_t sum = 0u;

    if (sample_cnt == 0u) {
        sample_cnt = 1u;
    } else if (sample_cnt > 16u) {
        sample_cnt = 16u;
    }

    /* 丢弃第 1 次哑采，清除 ADC 内部采样保持电容残余电荷 */
    (void)FsrAdc_ReadOnce();

    for (uint8_t i = 0u; i < sample_cnt; i++) {
        sum += (uint32_t)FsrAdc_ReadOnce();
    }

    return (uint16_t)((sum + (sample_cnt / 2u)) / sample_cnt);
}

/**
 * @brief  查询指定逻辑通道对应的物理接插件 IN1 (ZH1.5-11P) 引脚号
 * @param  ch: 逻辑压感通道号 (0 ~ 9)
 * @retval IN1 物理针脚号 (2 ~ 11); 越界返回 0
 */
uint8_t BSP_FSR_GetIn1Pin(uint8_t ch)
{
    if (ch >= BSP_FSR_CH_COUNT) {
        return 0u;
    }
    return s_mux_table[ch].in1_pin;
}
