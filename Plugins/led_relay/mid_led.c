/**
 * @file    mid_led.c
 * @brief   开关量/指示灯、继电器、非阻塞闪烁与有源蜂鸣节奏通用驱动插件实现
 */

#include "mid_led.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

#define LED_TIMER_PERIOD_MS     10u
#define LED_SLOW_HALF_MS        500u
#define LED_FAST_HALF_MS        150u

static bool                s_led_states[MID_OUT_COUNT] = { false, false, false, false };
static MID_LedMode_t       s_led_modes[MID_OUT_COUNT]  = { MID_LED_MODE_OFF };
static uint16_t            s_led_timers[MID_OUT_COUNT] = { 0u };

static MID_BuzzerDriver_t  s_beep_driver  = NULL;
static bool                s_beep_muted   = false;
static MID_BeepPattern_t   s_beep_mode    = MID_BEEP_OFF;
static bool                s_beep_phys    = false;
static uint16_t            s_beep_timer   = 0u;
static uint16_t            s_beep_half_ms = 0u;
static uint8_t             s_beep_toggles = 0u; /* 剩余翻转次数 (0=无限循环或常响) */

static TimerHandle_t       s_led_tmr      = NULL;

/**
 * @brief  直接驱动指定输出通道物理 GPIO
 */
static void LED_WritePhysical(MID_LED_ID id, bool on)
{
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

/**
 * @brief  直接驱动蜂鸣器物理输出
 */
static void Buzzer_WritePhysical(bool on)
{
    s_beep_phys = on;
    if (s_beep_driver != NULL) {
        s_beep_driver(on);
    }
#ifdef BUZZER_GPIO_Port
    else {
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
#endif
}

/**
 * @brief  10ms FreeRTOS 软件定时器回调：推进各路 LED 闪烁与蜂鸣器节拍
 */
static void MID_LED_TimerCallback(TimerHandle_t xTimer)
{
    (void)xTimer;

    taskENTER_CRITICAL();

    /* 1. 刷新全部 4 路指示灯闪烁节拍 */
    for (uint8_t i = 0u; i < (uint8_t)MID_OUT_COUNT; i++) {
        MID_LedMode_t mode = s_led_modes[i];
        if (mode == MID_LED_MODE_BLINK_SLOW || mode == MID_LED_MODE_BLINK_FAST) {
            uint16_t half_ms = (mode == MID_LED_MODE_BLINK_SLOW) ? LED_SLOW_HALF_MS : LED_FAST_HALF_MS;
            s_led_timers[i] += LED_TIMER_PERIOD_MS;
            if (s_led_timers[i] >= half_ms) {
                s_led_timers[i] = 0u;
                LED_WritePhysical((MID_LED_ID)i, !s_led_states[i]);
            }
        }
    }

    /* 2. 刷新有源蜂鸣器节拍 */
    if (s_beep_mode != MID_BEEP_OFF && s_beep_half_ms > 0u) {
        s_beep_timer += LED_TIMER_PERIOD_MS;
        if (s_beep_timer >= s_beep_half_ms) {
            s_beep_timer = 0u;
            if (s_beep_toggles > 0u) {
                s_beep_toggles--;
                if (s_beep_toggles == 0u) {
                    s_beep_mode = MID_BEEP_OFF;
                    Buzzer_WritePhysical(false);
                } else {
                    Buzzer_WritePhysical(!s_beep_phys);
                }
            } else {
                Buzzer_WritePhysical(!s_beep_phys);
            }
        }
    }

    taskEXIT_CRITICAL();
}

void MID_LED_Init(void)
{
    MID_LED_AllOff();

    if (s_led_tmr == NULL) {
        s_led_tmr = xTimerCreate("MID_LedTmr",
                                 pdMS_TO_TICKS(LED_TIMER_PERIOD_MS),
                                 pdTRUE,
                                 NULL,
                                 MID_LED_TimerCallback);
        if (s_led_tmr != NULL) {
            (void)xTimerStart(s_led_tmr, 0);
        }
    }
}

void MID_LED_Write(MID_LED_ID id, bool on)
{
    if (id >= MID_OUT_COUNT) {
        return;
    }
    s_led_modes[id]  = on ? MID_LED_MODE_ON : MID_LED_MODE_OFF;
    s_led_timers[id] = 0u;
    LED_WritePhysical(id, on);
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

void MID_LED_SetMode(MID_LED_ID id, MID_LedMode_t mode)
{
    if (id >= MID_OUT_COUNT || s_led_modes[id] == mode) {
        return;
    }

    bool sched = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched) {
        taskENTER_CRITICAL();
    }
    s_led_modes[id]  = mode;
    s_led_timers[id] = 0u;
    if (mode == MID_LED_MODE_OFF) {
        LED_WritePhysical(id, false);
    } else {
        /* 常亮或进入闪烁模式均立即点亮首个半周期 */
        LED_WritePhysical(id, true);
    }
    if (sched) {
        taskEXIT_CRITICAL();
    }
}

void MID_Buzzer_RegisterDriver(MID_BuzzerDriver_t driver_fn)
{
    s_beep_driver = driver_fn;
}

void MID_Buzzer_SetMute(bool muted)
{
    s_beep_muted = muted;
    if (muted) {
        MID_Buzzer_Stop();
    }
}

void MID_Buzzer_Trigger(MID_BeepPattern_t pattern, bool ignore_mute)
{
    if (pattern == MID_BEEP_OFF) {
        MID_Buzzer_Stop();
        return;
    }
    if (!ignore_mute && s_beep_muted) {
        return;
    }

    bool sched = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched) {
        taskENTER_CRITICAL();
    }
    s_beep_mode  = pattern;
    s_beep_timer = 0u;

    switch (pattern) {
        case MID_BEEP_ON:
            s_beep_half_ms = 0u;
            s_beep_toggles = 0u;
            break;
        case MID_BEEP_SHORT_ONCE:
            s_beep_half_ms = 80u;
            s_beep_toggles = 1u; /* 鸣 80ms 后关 */
            break;
        case MID_BEEP_TRIPLE:
            s_beep_half_ms = 100u;
            s_beep_toggles = 5u; /* 响-停-响-停-响 后关 */
            break;
        case MID_BEEP_ALARM_LOOP:
            s_beep_half_ms = 250u;
            s_beep_toggles = 0u; /* 持续循环鸣叫 */
            break;
        default:
            s_beep_mode    = MID_BEEP_OFF;
            s_beep_half_ms = 0u;
            s_beep_toggles = 0u;
            Buzzer_WritePhysical(false);
            if (sched) {
                taskEXIT_CRITICAL();
            }
            return;
    }

    Buzzer_WritePhysical(true);
    if (sched) {
        taskEXIT_CRITICAL();
    }
}

void MID_Buzzer_Stop(void)
{
    bool sched = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched) {
        taskENTER_CRITICAL();
    }
    s_beep_mode    = MID_BEEP_OFF;
    s_beep_timer   = 0u;
    s_beep_half_ms = 0u;
    s_beep_toggles = 0u;
    Buzzer_WritePhysical(false);
    if (sched) {
        taskEXIT_CRITICAL();
    }
}

void MID_LED_AllOff(void)
{
    for (uint8_t i = 0u; i < (uint8_t)MID_OUT_COUNT; i++) {
        MID_LED_Write((MID_LED_ID)i, false);
    }
    MID_Buzzer_Stop();
}
