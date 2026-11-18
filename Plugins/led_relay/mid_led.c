/**
 * @file    mid_led.c
 * @brief   开关量/指示灯与继电器通用输出驱动插件实现
 */

#include "mid_led.h"

static bool s_led_states[MID_OUT_COUNT] = {false, false, false, false};

void MID_LED_Init(void)
{
    MID_LED_AllOff();
}

void MID_LED_Write(MID_LED_ID id, bool on)
{
    if (id >= MID_OUT_COUNT) {
        return;
    }
    s_led_states[id] = on;

    switch (id) {
        case MID_OUT_1:
#ifdef LED1_GPIO_Port
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#elif defined(OUT1_GPIO_Port)
            HAL_GPIO_WritePin(OUT1_GPIO_Port, OUT1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
            break;

        case MID_OUT_2:
#ifdef LED2_GPIO_Port
            HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#elif defined(OUT2_GPIO_Port)
            HAL_GPIO_WritePin(OUT2_GPIO_Port, OUT2_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
            break;

        case MID_OUT_3:
#ifdef LED3_GPIO_Port
            HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#elif defined(OUT3_GPIO_Port)
            HAL_GPIO_WritePin(OUT3_GPIO_Port, OUT3_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
            break;

        case MID_OUT_4:
#ifdef LED4_GPIO_Port
            HAL_GPIO_WritePin(LED4_GPIO_Port, LED4_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#elif defined(OUT4_GPIO_Port)
            HAL_GPIO_WritePin(OUT4_GPIO_Port, OUT4_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
            break;

        default:
            break;
    }
}

void MID_LED_Toggle(MID_LED_ID id)
{
    if (id >= MID_OUT_COUNT) {
        return;
    }
    MID_LED_Write(id, !s_led_states[id]);
}

bool MID_LED_ReadState(MID_LED_ID id)
{
    if (id >= MID_OUT_COUNT) {
        return false;
    }
    return s_led_states[id];
}

void MID_LED_AllOff(void)
{
    for (uint8_t i = 0; i < MID_OUT_COUNT; i++) {
        MID_LED_Write((MID_LED_ID)i, false);
    }
}
