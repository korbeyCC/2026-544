#include "mid_led.h"

static bool s_led_states[MID_LED_COUNT] = {false, false};

void MID_LED_Write(MID_LED_ID id, bool on)
{
    if (id >= MID_LED_COUNT) return;
    s_led_states[id] = on;

    switch (id) {
#ifdef LED1_GPIO_Port
        case MID_LED_1: HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET); break;
#endif
#ifdef LED2_GPIO_Port
        case MID_LED_2: HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET); break;
#endif
        default: break;
    }
}

void MID_LED_Toggle(MID_LED_ID id)
{
    if (id >= MID_LED_COUNT) return;
    MID_LED_Write(id, !s_led_states[id]);
}

bool MID_LED_ReadState(MID_LED_ID id)
{
    if (id >= MID_LED_COUNT) return false;
    return s_led_states[id];
}
