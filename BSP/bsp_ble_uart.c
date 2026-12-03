/**
 * @file    bsp_ble_uart.c
 * @brief   2026-544 蓝牙模块 (HF-BL500) USART1 DMA + SPSC 无锁环形缓冲驱动实现
 * @details 数据通路设计：
 *          1. 接收：DMA1_Channel5 循环模式永不停机接收至 128B 硬件缓冲 ->
 *             HT/TC/IDLE 回调计算增量字节 -> 复用 RingBuf_Write() 灌入 256B 无锁缓冲 ->
 *             vTaskNotifyGiveFromISR() 立即唤醒消费者任务；
 *          2. 发送：通过 Mutex + TX 完成二值信号量保护 160B 发送缓冲，经 DMA1_Channel4 异步发送；
 *          3. 自愈：发生 ORE/FE/NE/PE 错误时在错误回调中清硬件错误并重启循环 DMA 接收。
 */

#include "bsp_ble_uart.h"
#include "bsp_GPIO.h"
#include "semphr.h"
#include <string.h>

/* =============================================================================
 * 1. 外设 HAL 句柄、DMA 缓冲与复用 SPSC 环形缓冲池
 * ============================================================================= */
static UART_HandleTypeDef s_huart1;
static DMA_HandleTypeDef  s_hdma_usart1_tx;
static DMA_HandleTypeDef  s_hdma_usart1_rx;

static uint8_t   s_dma_rx_buf[BSP_BLE_DMA_RX_BUF_SIZE]; /* DMA1_Ch5 循环接收缓冲 */
static uint16_t  s_dma_rx_last_pos = 0u;                /* 上次已提取到的 DMA 缓冲游标 */
static uint8_t   s_dma_tx_buf[BSP_BLE_TX_BUF_SIZE];     /* DMA1_Ch4 异步发送缓冲 */

static uint8_t   s_rx_ring_mem[BSP_BLE_RX_RING_SIZE];   /* RingBuf_t 底层存储数组 */
static RingBuf_t s_rx_ring;                             /* 复用的 SPSC 无锁环形缓冲控制块 */

/* =============================================================================
 * 2. RTOS 同步对象与统计计数
 * ============================================================================= */
static volatile TaskHandle_t    s_rx_notify_task = NULL;
static SemaphoreHandle_t        s_tx_mutex       = NULL;
static SemaphoreHandle_t        s_tx_done_sem    = NULL;
static volatile bool            s_tx_busy        = false;
static volatile bool            s_wakeup_active  = true;
static volatile BSP_BLE_Stats_t s_stats;

/* =============================================================================
 * 3. 内部辅助函数
 * ============================================================================= */

/**
 * @brief  启动或重启 USART1 循环 DMA + IDLE 接收
 * @param  无
 * @retval 无
 */
static void Ble_StartCircularRx(void)
{
    s_dma_rx_last_pos = 0u;
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&s_huart1, s_dma_rx_buf, BSP_BLE_DMA_RX_BUF_SIZE);
}

/* =============================================================================
 * 4. 对外公开驱动 API 实现
 * ============================================================================= */

/**
 * @brief  初始化 USART1 (PA9/PA10)、DMA1_Channel4(TX)、DMA1_Channel5(RX) 与 RingBuf_t
 * @param  无
 * @retval 无
 */
void BSP_BLE_Init(void)
{
    GPIO_InitTypeDef gpio_init = { 0 };

    /* 1. 初始化 SPSC 无锁环形缓冲池与统计 */
    (void)RingBuf_Init(&s_rx_ring, s_rx_ring_mem, BSP_BLE_RX_RING_SIZE);
    s_dma_rx_last_pos = 0u;
    s_tx_busy         = false;
    s_wakeup_active   = true;
    memset((void *)&s_stats, 0, sizeof(s_stats));

    /* 2. 创建发送互斥量与完成信号量 */
    if (s_tx_mutex == NULL) {
        s_tx_mutex = xSemaphoreCreateMutex();
    }
    if (s_tx_done_sem == NULL) {
        s_tx_done_sem = xSemaphoreCreateBinary();
        if (s_tx_done_sem != NULL) {
            (void)xSemaphoreGive(s_tx_done_sem); /* 初始状态发送通道空闲 */
        }
    }

    /* 3. 开启 GPIOA、USART1 与 DMA1 时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 4. 配置 PA9 (USART1_TX 复用推挽) 与 PA10 (USART1_RX 上拉输入防悬空误触发) */
    gpio_init.Pin   = GPIO_PIN_9;
    gpio_init.Mode  = GPIO_MODE_AF_PP;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    gpio_init.Pin  = GPIO_PIN_10;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    /* 5. 配置 DMA1_Channel5 (USART1_RX 循环模式) */
    s_hdma_usart1_rx.Instance                 = DMA1_Channel5;
    s_hdma_usart1_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    s_hdma_usart1_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_hdma_usart1_rx.Init.MemInc              = DMA_MINC_ENABLE;
    s_hdma_usart1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma_usart1_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    s_hdma_usart1_rx.Init.Mode                = DMA_CIRCULAR;
    s_hdma_usart1_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    (void)HAL_DMA_Init(&s_hdma_usart1_rx);

    /* 6. 配置 DMA1_Channel4 (USART1_TX 普通模式) */
    s_hdma_usart1_tx.Instance                 = DMA1_Channel4;
    s_hdma_usart1_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    s_hdma_usart1_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_hdma_usart1_tx.Init.MemInc              = DMA_MINC_ENABLE;
    s_hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma_usart1_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    s_hdma_usart1_tx.Init.Mode                = DMA_NORMAL;
    s_hdma_usart1_tx.Init.Priority            = DMA_PRIORITY_MEDIUM;
    (void)HAL_DMA_Init(&s_hdma_usart1_tx);

    /* 7. 绑定 DMA 句柄并初始化 USART1 (115200 8N1) */
    s_huart1.Instance          = USART1;
    s_huart1.Init.BaudRate     = BSP_BLE_BAUDRATE;
    s_huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    s_huart1.Init.StopBits     = UART_STOPBITS_1;
    s_huart1.Init.Parity       = UART_PARITY_NONE;
    s_huart1.Init.Mode         = UART_MODE_TX_RX;
    s_huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    s_huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    __HAL_LINKDMA(&s_huart1, hdmarx, s_hdma_usart1_rx);
    __HAL_LINKDMA(&s_huart1, hdmatx, s_hdma_usart1_tx);
    (void)HAL_UART_Init(&s_huart1);

    /* 8. 配置 NVIC 抢占优先级均为 6 (>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5, 安全调 RTOS API) */
    HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);

    HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

    HAL_NVIC_SetPriority(USART1_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    /* 9. 拉低 PB1 唤醒并使能 HF-BL500 串口接收，随后启动永不停机循环 DMA 接收 */
    BSP_BLE_SetWakeup(true);
    Ble_StartCircularRx();
}

/**
 * @brief  绑定待唤醒的蓝牙解析任务句柄
 * @param  task_handle: 消费者任务句柄 (NULL 表示取消通知)
 * @retval 无
 */
void BSP_BLE_BindRxTask(TaskHandle_t task_handle)
{
    s_rx_notify_task = task_handle;
}

/**
 * @brief  获取蓝牙接收 SPSC 环形缓冲控制块指针 (供上层协议 Peek + Drop 零拷贝滑窗解帧)
 * @param  无
 * @retval 接收环形缓冲控制块指针
 */
RingBuf_t *BSP_BLE_GetRxRing(void)
{
    return &s_rx_ring;
}

/**
 * @brief  通过 DMA1_Channel4 异步发送数据至 HF-BL500
 * @param  data      : 待发送数据指针
 * @param  len       : 发送字节长度 (1 ~ BSP_BLE_TX_BUF_SIZE)
 * @param  timeout_ms: 等待上一包 DMA 发送完成的超时时间 (毫秒)
 * @retval true-成功提交 DMA 发送; false-参数非法或超时
 */
bool BSP_BLE_Send(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (data == NULL || len == 0u || len > BSP_BLE_TX_BUF_SIZE) {
        return false;
    }

    bool sched_running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (sched_running && s_tx_mutex != NULL) {
        if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            return false;
        }
    }

    /* 等待上一包 DMA 发送完毕 */
    bool ready = true;
    if (sched_running && s_tx_done_sem != NULL) {
        if (xSemaphoreTake(s_tx_done_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            ready = false;
        }
    } else {
        uint32_t start = HAL_GetTick();
        while (s_tx_busy) {
            if ((HAL_GetTick() - start) >= timeout_ms) {
                ready = false;
                break;
            }
        }
    }

    if (!ready) {
        if (sched_running && s_tx_mutex != NULL) {
            (void)xSemaphoreGive(s_tx_mutex);
        }
        return false;
    }

    /* 若此前模块处于睡眠态，依据手册要求先拉低 WAKEUP 并延时 >= 2ms */
    if (!s_wakeup_active) {
        BSP_BLE_SetWakeup(true);
        if (sched_running) {
            vTaskDelay(pdMS_TO_TICKS(3u));
        } else {
            HAL_Delay(3u);
        }
    }

    memcpy(s_dma_tx_buf, data, len);
    s_tx_busy = true;

    HAL_StatusTypeDef st = HAL_UART_Transmit_DMA(&s_huart1, s_dma_tx_buf, len);
    if (st == HAL_OK) {
        s_stats.tx_total_bytes += len;
    } else {
        s_tx_busy = false;
        if (sched_running && s_tx_done_sem != NULL) {
            (void)xSemaphoreGive(s_tx_done_sem);
        }
    }

    if (sched_running && s_tx_mutex != NULL) {
        (void)xSemaphoreGive(s_tx_mutex);
    }
    return (st == HAL_OK);
}

/**
 * @brief  从接收 RingBuf 批量读取并消耗数据 (仅允许单一消费者任务调用)
 * @param  out_buf: 输出缓冲区指针
 * @param  max_len: 最多读取字节数
 * @retval 实际读出的字节数
 */
uint16_t BSP_BLE_RingRead(uint8_t *out_buf, uint16_t max_len)
{
    return (uint16_t)RingBuf_Read(&s_rx_ring, out_buf, (uint32_t)max_len);
}

/**
 * @brief  查询接收 RingBuf 当前可读字节数
 * @param  无
 * @retval 当前可读字节数
 */
uint16_t BSP_BLE_RingAvailable(void)
{
    return (uint16_t)RingBuf_GetUsed(&s_rx_ring);
}

/**
 * @brief  控制 HF-BL500 的 WAKEUP (PB1) 唤醒/睡眠状态
 * @param  wakeup: true-拉低 PB1 使能模块串口接收; false-拉高 PB1 允许休眠
 * @retval 无
 */
void BSP_BLE_SetWakeup(bool wakeup)
{
    HAL_GPIO_WritePin(BSP_BLE_EN_PORT, BSP_BLE_EN_PIN, wakeup ? GPIO_PIN_RESET : GPIO_PIN_SET);
    s_wakeup_active = wakeup;
}

/**
 * @brief  读取 HF-BL500 的 BCTS (PA5) 引脚状态
 * @param  无
 * @retval true-高电平; false-低电平
 */
bool BSP_BLE_ReadBcts(void)
{
    return (HAL_GPIO_ReadPin(BSP_BLE_BCTS_PORT, BSP_BLE_BCTS_PIN) == GPIO_PIN_SET);
}

/**
 * @brief  获取蓝牙底层串口收发与错误自愈统计快照
 * @param  out: 输出统计结构体指针
 * @retval 无
 */
void BSP_BLE_GetStats(BSP_BLE_Stats_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *out                = s_stats;
    out->rx_ring_drops  = s_rx_ring.overflow;
    taskEXIT_CRITICAL();
}

/* =============================================================================
 * 5. 中断入口桥接与 HAL 回调实现
 * ============================================================================= */

/**
 * @brief  USART1 全局中断处理入口
 * @param  无
 * @retval 无
 */
void BSP_BLE_UartIrqHandler(void)
{
    HAL_UART_IRQHandler(&s_huart1);
}

/**
 * @brief  DMA1_Channel4 (USART1_TX) 中断处理入口
 * @param  无
 * @retval 无
 */
void BSP_BLE_DmaTxIrqHandler(void)
{
    HAL_DMA_IRQHandler(&s_hdma_usart1_tx);
}

/**
 * @brief  DMA1_Channel5 (USART1_RX) 中断处理入口
 * @param  无
 * @retval 无
 */
void BSP_BLE_DmaRxIrqHandler(void)
{
    HAL_DMA_IRQHandler(&s_hdma_usart1_rx);
}

/**
 * @brief  HAL 串口接收事件回调 (循环 DMA HT / TC / IDLE 均会进入，计算增量灌入 RingBuf_t)
 * @param  huart: 触发中断的串口句柄
 * @param  Size : 当前 DMA 写指针位置 (0 ~ BSP_BLE_DMA_RX_BUF_SIZE)
 * @retval 无
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != USART1) {
        return;
    }

    s_stats.rx_event_cnt++;

    if (Size > BSP_BLE_DMA_RX_BUF_SIZE) {
        Size = BSP_BLE_DMA_RX_BUF_SIZE;
    }

    uint32_t pushed = 0u;

    if (Size != s_dma_rx_last_pos) {
        if (Size > s_dma_rx_last_pos) {
            /* 未绕回 (含 0->128 与 64->128 满缓冲 TC)：批量写入 [last_pos, Size) */
            pushed = RingBuf_Write(&s_rx_ring,
                                   &s_dma_rx_buf[s_dma_rx_last_pos],
                                   (uint32_t)(Size - s_dma_rx_last_pos));
        } else {
            /* 已绕回：先写尾段 [last_pos, SIZE)，再写头段 [0, Size) */
            pushed = RingBuf_Write(&s_rx_ring,
                                   &s_dma_rx_buf[s_dma_rx_last_pos],
                                   (uint32_t)(BSP_BLE_DMA_RX_BUF_SIZE - s_dma_rx_last_pos));
            if (Size > 0u) {
                pushed += RingBuf_Write(&s_rx_ring, &s_dma_rx_buf[0], (uint32_t)Size);
            }
        }
        s_dma_rx_last_pos       = (Size >= BSP_BLE_DMA_RX_BUF_SIZE) ? 0u : Size;
        s_stats.rx_total_bytes += pushed;
    }

    if (pushed > 0u && s_rx_notify_task != NULL) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(s_rx_notify_task, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief  HAL 串口 DMA 发送完成回调 (释放 TX 信号量供下一次发送使用)
 * @param  huart: 触发中断的串口句柄
 * @retval 无
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }

    s_tx_busy = false;
    if (s_tx_done_sem != NULL) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        (void)xSemaphoreGiveFromISR(s_tx_done_sem, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief  HAL 串口硬件错误回调 (强干扰下 ORE/NE/FE/PE 毫秒级清错并自愈重启接收)
 * @param  huart: 发生错误的串口句柄
 * @retval 无
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }

    s_stats.uart_err_cnt++;

    /* 读 SR -> DR 清除硬件 ORE/NE/FE/PE 异常标志并重置接收通路 */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    (void)HAL_UART_AbortReceive(huart);
    Ble_StartCircularRx();
}
