/**
 * @file    bsp_GPIO.c
 * @brief   2026-544 V1.1 硬件板载 GPIO 初始化实现
 * @details 上电第一时间禁用 JTAG（仅保留 SWD）以释放 PB3/PB4/PA15，
 *          并按“先置安全输出锁存电平、再配置推挽方向”的顺序消除上电毛刺。
 */

#include "bsp_GPIO.h"

/**
 * @brief  初始化 2026-544 全部板级控制与状态 GPIO（含禁 JTAG 与安全初始电平）
 * @param  无
 * @retval 无
 */
void BSP_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio_init = { 0 };

    /* 1. 开启 GPIO 与 AFIO 时钟，关闭 JTAG 仅保留 SWD 以释放 PA15 / PB3 / PB4 */
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    /* 2. 先预置全部输出引脚的安全初始电平，防止切换为推挽瞬间出现误动作毛刺 */
    /* 灯带控制：先关总电源 (PA8=1)，并关闭数据缓冲输出 (PB5=1 高阻下拉) */
    HAL_GPIO_WritePin(BSP_LED_PWR_PORT, BSP_LED_PWR_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BSP_LED_OE_PORT,  BSP_LED_OE_PIN,  GPIO_PIN_SET);

    /* 压感模拟开关：两片 INH 全拉高断开，地址线默认归零 */
    HAL_GPIO_WritePin(BSP_MUX_INH1_PORT, BSP_MUX_INH1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BSP_MUX_INH2_PORT, BSP_MUX_INH2_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BSP_MUX_A_PORT,    BSP_MUX_A_PIN,    GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BSP_MUX_B_PORT,    BSP_MUX_B_PIN,    GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BSP_MUX_C_PORT,    BSP_MUX_C_PIN,    GPIO_PIN_RESET);

    /* 蓝牙控制：PB1=0 使能模块串口接收，PA7=1 防止误触发恢复出厂设置 */
    HAL_GPIO_WritePin(BSP_BLE_EN_PORT, BSP_BLE_EN_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BSP_BLE_FR_PORT, BSP_BLE_FR_PIN, GPIO_PIN_SET);

    /* SW6106 按键控制：PB12=0 保持释放态 */
    HAL_GPIO_WritePin(BSP_SW_KEY_PORT, BSP_SW_KEY_PIN, GPIO_PIN_RESET);

    /* 3. 配置 GPIOA 输出引脚：PA7(蓝牙FR)、PA8(灯带电源)、PA11(MUX_INH2)、PA12(MUX_C)、PA15(MUX_B) */
    gpio_init.Pin   = BSP_BLE_FR_PIN | BSP_LED_PWR_PIN | BSP_MUX_INH2_PIN |
                      BSP_MUX_C_PIN  | BSP_MUX_B_PIN;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    /* 4. 配置 GPIOB 输出引脚：PB1(蓝牙EN)、PB3(MUX_A)、PB4(MUX_INH1)、PB5(灯带OE#)、PB12(SW_KEY) */
    gpio_init.Pin   = BSP_BLE_EN_PIN | BSP_MUX_A_PIN | BSP_MUX_INH1_PIN |
                      BSP_LED_OE_PIN | BSP_SW_KEY_PIN;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    /* 5. 配置蓝牙 BCTS 状态输入引脚 (PA5: 下拉输入，有数据拉高) */
    gpio_init.Pin  = BSP_BLE_BCTS_PIN;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(BSP_BLE_BCTS_PORT, &gpio_init);

    /* 6. 配置 SW6106 预留通信/中断引脚为浮空输入，避免硬件未修复前产生电平冲突 */
    gpio_init.Pin  = BSP_SW_SCK_PIN | BSP_SW_SDA_PIN | BSP_SW_IRQ_PIN;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio_init);
}
