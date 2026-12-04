/**
 * @file    bsp_ws2812.c
 * @brief   2026-544 幻彩灯带 (XGM-HC0807-0512-001 / WS2812B 兼容) 乒乓 DMA 驱动实现
 * @details 时序核算 (TIM2 时钟 = 72MHz，周期 ARR = 89 -> 90 ticks = 1.250us = 800kHz)：
 *          - 0 码：CCR1 = 23 -> T0H = 0.319us (规格书 0.20~0.40us，典型 0.32us)，T0L = 0.931us (>0.80us)
 *          - 1 码：CCR1 = 48 -> T1H = 0.667us (规格书 0.58~1.00us，典型 0.64us)，T1L = 0.583us (>0.20us)
 *          - Reset：末尾连续输出 2 个全 0 半区 (单半区 4 珠 = 96 周期 = 120us > 规格书 80us)
 */

#include "bsp_ws2812.h"
#include "bsp_GPIO.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* =============================================================================
 * 1. 硬件时序与乒乓缓冲常量定义
 * ============================================================================= */
#define WS2812_TIM_ARR           89u /* 72MHz / (89 + 1) = 800kHz (1.25us/bit) */
#define WS2812_BIT_0_DUTY        23u /* 0 码高电平 23/72 = 0.319us */
#define WS2812_BIT_1_DUTY        48u /* 1 码高电平 48/72 = 0.667us */
#define WS2812_BIT_RESET_DUTY    0u  /* Reset 复位码恒低电平 */

#define WS2812_BITS_PER_LED      24u                                      /* 每颗灯珠 24 bit (G7..G0, R7..R0, B7..B0) */
#define WS2812_HALF_LEDS         4u                                       /* 乒乓单半区灯珠数 (4 珠 × 24 = 96 ticks = 120us) */
#define WS2812_BUF_LEDS          (WS2812_HALF_LEDS * 2u)                  /* 总缓冲 8 珠 */
#define WS2812_HALF_LEN          (WS2812_HALF_LEDS * WS2812_BITS_PER_LED) /* 96 半字 */
#define WS2812_BUF_LEN           (WS2812_BUF_LEDS * WS2812_BITS_PER_LED)  /* 192 半字 = 384B */
#define WS2812_RESET_HALVES_NEED 2u                                       /* 尾段发送 2 个全 0 半区，保证末位推出且 Reset >= 120us */

/* =============================================================================
 * 2. 静态私有状态与显存缓冲
 * ============================================================================= */
/* 8 珠乒乓循环 DMA 缓冲 (384 字节)，直接搬运至 TIM2->CCR1 */
static uint16_t s_dma_buf[WS2812_BUF_LEN];

/* 双缓冲显存：按物理 GRB 字节序存储 (每份 150 × 3 = 450 字节) */
static uint8_t s_draw_grb[BSP_WS2812_LED_COUNT][3];
static uint8_t s_tx_grb[BSP_WS2812_LED_COUNT][3];

/* DMA 发送状态机控制变量 (由优先级 1 ISR 更新) */
static volatile bool s_tx_busy         = false; /* 当前帧 DMA 发送忙标志 */
static volatile bool s_power_on        = false; /* 灯带高边供电状态 */
static volatile bool s_flash_locked    = false; /* Flash 擦写期间禁止开启新帧标志 */
static volatile uint16_t s_next_led    = 0u;    /* 下一个待编码写入半区的物理灯珠索引 */
static volatile uint8_t s_reset_halves = 0u;    /* 已送入全 0 Reset 半区计数 */

/* =============================================================================
 * 3. 内部辅助函数 (纯内存极速编码，供任务与高优先级 ISR 共用)
 * ============================================================================= */

/**
 * @brief  将 1 颗灯珠的 GRB 三字节编码为 24 个 PWM 占空比半字
 * @param  dst: 目标占空比数组指针 (长度至少 24 个 uint16_t)
 * @param  grb: 指向该灯珠 3 字节 GRB 数据的指针
 * @retval 无
 */
static void Ws2812_EncodeOneLed(uint16_t *dst, const uint8_t grb[3])
{
    for (uint8_t ch = 0u; ch < 3u; ch++) {
        uint8_t byte_val = grb[ch];
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            *dst++ = ((byte_val & 0x80u) != 0u) ? WS2812_BIT_1_DUTY : WS2812_BIT_0_DUTY;
            byte_val <<= 1u;
        }
    }
}

/**
 * @brief  填充乒乓 DMA 缓冲的指定半区 (4 颗灯珠 = 96 半字)
 * @param  half_buf: 指向前半区 s_dma_buf[0] 或后半区 s_dma_buf[96]
 * @retval 无
 */
static void Ws2812_FillHalfBuffer(uint16_t *half_buf)
{
    uint16_t idx = s_next_led;

    if (idx >= BSP_WS2812_LED_COUNT) {
        /* 全部 150 颗灯珠数据已编码完毕，整半区填 0 输出 Reset 低电平 */
        memset(half_buf, 0, WS2812_HALF_LEN * sizeof(uint16_t));
        if (s_reset_halves < 255u) {
            s_reset_halves++;
        }
        return;
    }

    for (uint8_t i = 0u; i < WS2812_HALF_LEDS; i++) {
        uint16_t *slot = &half_buf[(uint16_t)i * WS2812_BITS_PER_LED];
        if (idx < BSP_WS2812_LED_COUNT) {
            Ws2812_EncodeOneLed(slot, s_tx_grb[idx]);
            idx++;
        } else {
            /* 本半区尾部不足 4 颗的余量直接填 0 作为 Reset 起始段 */
            memset(slot, 0, WS2812_BITS_PER_LED * sizeof(uint16_t));
        }
    }

    s_next_led = idx;
}

/**
 * @brief  复位 TIM2 输出为低电平并禁用 DMA1_Channel2（供停机与启动前复用）
 * @param  无
 * @retval 无
 */
static void Ws2812_ResetPeripheral(void)
{
    /* 1. 关闭定时器计数与 Update DMA 请求，清零 CCR1/CNT 并 UG 更新影子寄存器确保 PA0 恒低 */
    TIM2->CR1 &= ~TIM_CR1_CEN;
    TIM2->DIER &= ~TIM_DIER_UDE;
    TIM2->CCR1 = WS2812_BIT_RESET_DUTY;
    TIM2->CNT  = 0u;
    TIM2->EGR  = TIM_EGR_UG;
    TIM2->SR   = 0u;

    /* 2. 关闭 DMA1_Channel2 并清除全部挂起中断标志 */
    DMA1_Channel2->CCR &= ~(DMA_CCR_EN | DMA_CCR_HTIE | DMA_CCR_TCIE);
    DMA1->IFCR = DMA_IFCR_CGIF2;
}

/**
 * @brief  立刻停止 TIM2 与 DMA1_Channel2，清除发送忙标志并保持 PA0 低电平
 * @param  无
 * @retval 无
 */
static void Ws2812_StopTransfer(void)
{
    Ws2812_ResetPeripheral();
    s_tx_busy = false;
}

/**
 * @brief  RTOS/裸机自适应毫秒延时 (用于电源上电稳定等待)
 * @param  ms: 延时毫秒数
 * @retval 无
 */
static void Ws2812_DelayMs(uint32_t ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        vTaskDelay(pdMS_TO_TICKS(ms));
    } else {
        HAL_Delay(ms);
    }
}

/* =============================================================================
 * 4. 对外公开驱动 API 实现
 * ============================================================================= */

/**
 * @brief  初始化 WS2812B 灯带 TIM2_CH1 (PA0) 与 DMA1_Channel2 (TIM2_UP) 乒乓驱动
 * @param  无
 * @retval 无
 */
void BSP_WS2812_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    /* 1. 开启 GPIOA、TIM2 与 DMA1 外设时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 2. 配置 PA0 为 TIM2_CH1 复用推挽高速输出 (50MHz 保障 800kHz 边沿陡峭) */
    gpio_init.Pin   = GPIO_PIN_0;
    gpio_init.Mode  = GPIO_MODE_AF_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    /* 3. 复位并配置 TIM2：72MHz / 90 = 800kHz，CH1 PWM1 模式 + 预装载使能 */
    TIM2->CR1  = 0u;
    TIM2->DIER = 0u;
    TIM2->PSC  = 0u;
    TIM2->ARR  = WS2812_TIM_ARR;
    TIM2->CCR1 = WS2812_BIT_RESET_DUTY;

    /* OC1M = 110 (PWM Mode 1), OC1PE = 1 (CCR1 预装载使能) */
    TIM2->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    /* CC1E = 1 (使能 CH1 输出), CC1P = 0 (高电平有效) */
    TIM2->CCER = TIM_CCER_CC1E;
    /* ARPE = 1 (ARR 预装载使能) */
    TIM2->CR1 = TIM_CR1_ARPE;
    /* 产生一次软件更新将 ARR/CCR1=0 装入影子寄存器，确保 PA0 初始恒低 */
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR  = 0u;

    /* 4. 配置 DMA1_Channel2 (TIM2_UP -> TIM2->CCR1)：循环模式、16位、内存自增、超高优先级 */
    DMA1_Channel2->CCR  = 0u;
    DMA1->IFCR          = DMA_IFCR_CGIF2;
    DMA1_Channel2->CPAR = (uint32_t)&TIM2->CCR1;
    DMA1_Channel2->CMAR = (uint32_t)s_dma_buf;
    DMA1_Channel2->CCR  = DMA_CCR_DIR      /* 内存 -> 外设 */
                         | DMA_CCR_CIRC    /* 循环乒乓模式 */
                         | DMA_CCR_MINC    /* 内存地址递增 */
                         | DMA_CCR_PSIZE_0 /* 外设数据宽度 16-bit */
                         | DMA_CCR_MSIZE_0 /* 内存数据宽度 16-bit */
                         | DMA_CCR_PL_1    /* 最高 DMA 仲裁优先级 (Very High) */
                         | DMA_CCR_PL_0;

    /* 5. 配置 DMA1_Channel2 中断抢占优先级为 1 (高于 FreeRTOS 临界区优先级 5) */
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 1u, 0u);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    /* 6. 清空显存与状态 */
    memset(s_draw_grb, 0, sizeof(s_draw_grb));
    memset(s_tx_grb, 0, sizeof(s_tx_grb));
    memset(s_dma_buf, 0, sizeof(s_dma_buf));
    s_tx_busy      = false;
    s_power_on     = false;
    s_flash_locked = false;
}

/**
 * @brief  按防倒灌时序开启灯带供电 (先 PA8=0 开电源 -> 延时 5ms -> 再 PB5=0 使能数据缓冲)
 * @param  无
 * @retval 无
 */
void BSP_WS2812_PowerOn(void)
{
    /* 1. 确保数据缓冲先处于高阻禁用态，并保持 PA0 低电平 */
    HAL_GPIO_WritePin(BSP_LED_OE_PORT, BSP_LED_OE_PIN, GPIO_PIN_SET);
    Ws2812_StopTransfer();

    /* 2. 拉低 PA8 (MOSCF_1 = 0) 导通光耦与高边 PMOS 给灯带供电 */
    HAL_GPIO_WritePin(BSP_LED_PWR_PORT, BSP_LED_PWR_PIN, GPIO_PIN_RESET);

    /* 3. 等待 5ms 让灯带供电电源轨建立稳定 */
    Ws2812_DelayMs(5u);

    /* 4. 拉低 PB5 (1OE# = 0) 使能 RS4G125XP 缓冲器输出 */
    HAL_GPIO_WritePin(BSP_LED_OE_PORT, BSP_LED_OE_PIN, GPIO_PIN_RESET);
    s_power_on = true;

    /* 5. 立即发送一帧全黑数据，消除灯珠刚上电时的随机残留亮色 */
    BSP_WS2812_ClearAll();
    (void)BSP_WS2812_Refresh();
}

/**
 * @brief  按防倒灌时序关断灯带供电 (先等帧空闲 -> PB5=1 禁缓冲高阻 -> 再 PA8=1 关 PMOS)
 * @param  无
 * @retval 无
 */
void BSP_WS2812_PowerOff(void)
{
    uint32_t wait = 0u;

    /* 1. 等待正在发送的帧结束 (最多等 15ms) */
    while (s_tx_busy && wait < 15u) {
        Ws2812_DelayMs(1u);
        wait++;
    }
    Ws2812_StopTransfer();

    /* 2. 先拉高 PB5 禁用数据缓冲 (数据线经 R1 10K 下拉为 0V) */
    HAL_GPIO_WritePin(BSP_LED_OE_PORT, BSP_LED_OE_PIN, GPIO_PIN_SET);

    /* 3. 再拉高 PA8 切断灯带高边 PMOS 电源 */
    HAL_GPIO_WritePin(BSP_LED_PWR_PORT, BSP_LED_PWR_PIN, GPIO_PIN_SET);
    s_power_on = false;
}

/**
 * @brief  查询当前灯带电源是否处于开启态
 * @param  无
 * @retval true-灯带电源已开启; false-灯带电源已关断
 */
bool BSP_WS2812_IsPowerOn(void)
{
    return s_power_on;
}

/**
 * @brief  清空绘制显存为全黑 (0, 0, 0)
 * @param  无
 * @retval 无
 */
void BSP_WS2812_ClearAll(void)
{
    memset(s_draw_grb, 0, sizeof(s_draw_grb));
}

/**
 * @brief  将全部绘制显存统一填充为指定 RGB 颜色
 * @param  r: 红色通道值 (0 ~ 255)
 * @param  g: 绿色通道值 (0 ~ 255)
 * @param  b: 蓝色通道值 (0 ~ 255)
 * @retval 无
 */
void BSP_WS2812_FillAll(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint16_t i = 0u; i < BSP_WS2812_LED_COUNT; i++) {
        s_draw_grb[i][0] = g;
        s_draw_grb[i][1] = r;
        s_draw_grb[i][2] = b;
    }
}

/**
 * @brief  设置指定物理序号灯珠的 RGB 颜色 (自动转换为 GRB 字节序)
 * @param  phys_idx: 物理灯珠索引 (0 ~ BSP_WS2812_LED_COUNT - 1)
 * @param  r       : 红色通道值 (0 ~ 255)
 * @param  g       : 绿色通道值 (0 ~ 255)
 * @param  b       : 蓝色通道值 (0 ~ 255)
 * @retval 无
 */
void BSP_WS2812_SetPixel(uint16_t phys_idx, uint8_t r, uint8_t g, uint8_t b)
{
    if (phys_idx >= BSP_WS2812_LED_COUNT) {
        return;
    }
    s_draw_grb[phys_idx][0] = g;
    s_draw_grb[phys_idx][1] = r;
    s_draw_grb[phys_idx][2] = b;
}

/**
 * @brief  将绘制显存快照提交并启动一次异步乒乓 DMA 刷新
 * @param  无
 * @retval true-成功启动本帧 DMA 刷新; false-上一帧仍在发送、电源未开或 Flash 正在锁定
 */
bool BSP_WS2812_Refresh(void)
{
    if (!s_power_on || s_tx_busy || s_flash_locked) {
        return false;
    }

    /* 1. 拷贝绘制缓冲到发送快照，确保后台 DMA 发送期间上层可安全绘制下一帧 */
    memcpy(s_tx_grb, s_draw_grb, sizeof(s_tx_grb));

    /* 2. 初始化发送状态并预填充前后两个半区 (灯珠 0..7) */
    s_tx_busy      = true;
    s_next_led     = 0u;
    s_reset_halves = 0u;
    Ws2812_FillHalfBuffer(&s_dma_buf[0]);
    Ws2812_FillHalfBuffer(&s_dma_buf[WS2812_HALF_LEN]);

    /* 3. 复位定时器计数器与 DMA 状态，确保第 0 周期干净低电平后从 s_dma_buf[0] 精准输出 */
    Ws2812_ResetPeripheral();

    /* 4. 配置 DMA 传输计数并开启 HT / TC 中断与通道 */
    DMA1_Channel2->CNDTR = WS2812_BUF_LEN;
    DMA1_Channel2->CCR |= (DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_EN);

    /* 5. 使能 TIM2_UP DMA 请求并启动 TIM2 输出 */
    TIM2->DIER |= TIM_DIER_UDE;
    TIM2->CR1 |= TIM_CR1_CEN;

    return true;
}

/**
 * @brief  查询当前 DMA 帧是否正在发送中
 * @param  无
 * @retval true-正在发送; false-已空闲
 */
bool BSP_WS2812_IsBusy(void)
{
    return s_tx_busy;
}

/**
 * @brief  锁定灯带刷新并等待当前正在发送的 DMA 帧完成 (供 Flash 擦写前防花屏同步)
 * @param  timeout_ms: 最大等待超时时间 (毫秒)
 * @retval true-已安全进入空闲并加锁; false-等待超时 (仍保持锁定)
 */
bool BSP_WS2812_LockAndWaitIdle(uint32_t timeout_ms)
{
    uint32_t elapsed = 0u;

    s_flash_locked = true;
    while (s_tx_busy && elapsed < timeout_ms) {
        Ws2812_DelayMs(1u);
        elapsed++;
    }
    return (!s_tx_busy);
}

/**
 * @brief  解除灯带刷新锁定 (供 Flash 擦写完成后调用)
 * @param  无
 * @retval 无
 */
void BSP_WS2812_Unlock(void)
{
    s_flash_locked = false;
}

/**
 * @brief  DMA1_Channel2 乒乓传输中断处理函数 (抢占优先级 1，严禁调用任何 FreeRTOS API)
 * @param  无
 * @retval 无
 */
void BSP_WS2812_DmaIrqHandler(void)
{
    uint32_t isr = DMA1->ISR;

    /* 1. 半传输完成 (HTIF2)：前半区已发送完毕，若 Reset 已发足则停机，否则填充前半区 */
    if ((isr & DMA_ISR_HTIF2) != 0u) {
        DMA1->IFCR = DMA_IFCR_CHTIF2;
        if (s_reset_halves >= WS2812_RESET_HALVES_NEED) {
            Ws2812_StopTransfer();
            return;
        }
        Ws2812_FillHalfBuffer(&s_dma_buf[0]);
    }

    /* 2. 全传输完成 (TCIF2)：后半区已发送完毕，若 Reset 已发足则停机，否则填充后半区 */
    if ((isr & DMA_ISR_TCIF2) != 0u) {
        DMA1->IFCR = DMA_IFCR_CTCIF2;
        if (s_reset_halves >= WS2812_RESET_HALVES_NEED) {
            Ws2812_StopTransfer();
            return;
        }
        Ws2812_FillHalfBuffer(&s_dma_buf[WS2812_HALF_LEN]);
    }
}
