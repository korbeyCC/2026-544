/**
 * @file    mid_motor.c
 * @brief   通用多路电机档位映射、防带速换向与堵转解锁安全控制插件实现
 */

#include "mid_motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include <string.h>

#define MOTOR_TIMER_PERIOD_MS   10u

typedef enum {
    MOT_ST_STOPPED = 0,         /**< 静止停转 */
    MOT_ST_RUNNING,             /**< 正常 PWM 驱动运转 */
    MOT_ST_DIR_WAIT_STOP,       /**< 换向前强制 0% 停稳等待 */
    MOT_ST_UNLOCK_HOLD          /**< 堵转自锁 PWM=0 复位保持 */
} MID_MotorState_t;

typedef struct {
    MID_Motor_Config_t cfg;
    MID_MotorState_t   state;
    MID_Motor_Dir_t    curr_dir;
    MID_Motor_Dir_t    target_dir;
    uint16_t           target_permille;
    uint16_t           wait_ms;     /**< 换向 / 解锁剩余等待时间 (ms) */
    uint32_t           run_ms;      /**< 本次连续有效输出时长 (ms) */
    uint32_t           stop_ms;     /**< 已停机时长 (用于短停后立即换向补足死区) */
} MID_MotorCtrl_t;

static MID_MotorCtrl_t s_mot[MID_MOTOR_MAX_CHANNELS];
static MID_Motor_HwOps_t s_ops      = { NULL, NULL, NULL };
static uint8_t         s_ch_count   = 0u;
static TimerHandle_t   s_motor_tmr  = NULL;

static void Motor_HwSetDuty(uint8_t ch, uint16_t permille)
{
    if (s_ops.set_duty_permille != NULL) {
        s_ops.set_duty_permille(ch, permille);
    }
}

static void Motor_HwSetDir(uint8_t ch, MID_Motor_Dir_t dir)
{
    if (s_ops.set_dir != NULL) {
        s_ops.set_dir(ch, dir);
    }
}

/**
 * @brief  10ms FreeRTOS 软件定时器回调：推进换向死区、解锁保持与运行计时
 */
static void MID_Motor_TimerCallback(TimerHandle_t xTimer)
{
    (void)xTimer;

    taskENTER_CRITICAL();
    for (uint8_t i = 0u; i < s_ch_count; i++) {
        MID_MotorCtrl_t *m = &s_mot[i];

        switch (m->state) {
            case MOT_ST_STOPPED:
                if (m->stop_ms < 60000u) {
                    m->stop_ms += MOTOR_TIMER_PERIOD_MS;
                }
                m->run_ms = 0u;
                break;

            case MOT_ST_RUNNING:
                if (m->run_ms < 0xFFFFFF00u) {
                    m->run_ms += MOTOR_TIMER_PERIOD_MS;
                }
                m->stop_ms = 0u;
                break;

            case MOT_ST_DIR_WAIT_STOP:
                m->run_ms = 0u;
                if (m->wait_ms > MOTOR_TIMER_PERIOD_MS) {
                    m->wait_ms -= MOTOR_TIMER_PERIOD_MS;
                } else {
                    m->wait_ms  = 0u;
                    m->curr_dir = m->target_dir;
                    Motor_HwSetDir(i, m->curr_dir);

                    if (m->target_permille > 0u) {
                        Motor_HwSetDuty(i, m->target_permille);
                        m->state   = MOT_ST_RUNNING;
                        m->stop_ms = 0u;
                    } else {
                        Motor_HwSetDuty(i, 0u);
                        m->state   = MOT_ST_STOPPED;
                        m->stop_ms = m->cfg.dir_deadtime_ms;
                    }
                }
                break;

            case MOT_ST_UNLOCK_HOLD:
                m->run_ms = 0u;
                if (m->wait_ms > MOTOR_TIMER_PERIOD_MS) {
                    m->wait_ms -= MOTOR_TIMER_PERIOD_MS;
                } else {
                    m->wait_ms = 0u;
                    m->state   = MOT_ST_STOPPED;
                    m->stop_ms = m->cfg.dir_deadtime_ms;
                }
                break;

            default:
                m->state = MOT_ST_STOPPED;
                Motor_HwSetDuty(i, 0u);
                break;
        }
    }
    taskEXIT_CRITICAL();
}

void MID_Motor_Init(uint8_t ch_count, const MID_Motor_HwOps_t *ops)
{
    if (ch_count > MID_MOTOR_MAX_CHANNELS) {
        ch_count = MID_MOTOR_MAX_CHANNELS;
    }
    s_ch_count = ch_count;

    if (ops != NULL) {
        s_ops = *ops;
    } else {
        memset(&s_ops, 0, sizeof(s_ops));
    }

    if (s_ops.emergency_stop_all != NULL) {
        s_ops.emergency_stop_all();
    }

    for (uint8_t i = 0u; i < s_ch_count; i++) {
        s_mot[i].cfg.min_permille    = 200u;
        s_mot[i].cfg.max_permille    = MID_MOTOR_DUTY_MAX_PERMILLE;
        s_mot[i].cfg.max_level       = 10u;
        s_mot[i].cfg.dir_deadtime_ms = MID_MOTOR_DEFAULT_DEADTIME_MS;
        s_mot[i].cfg.unlock_hold_ms  = MID_MOTOR_DEFAULT_UNLOCK_MS;

        s_mot[i].state           = MOT_ST_STOPPED;
        s_mot[i].curr_dir        = MID_MOTOR_DIR_CW;
        s_mot[i].target_dir      = MID_MOTOR_DIR_CW;
        s_mot[i].target_permille = 0u;
        s_mot[i].wait_ms         = 0u;
        s_mot[i].run_ms          = 0u;
        s_mot[i].stop_ms         = MID_MOTOR_DEFAULT_DEADTIME_MS;

        Motor_HwSetDuty(i, 0u);
        Motor_HwSetDir(i, MID_MOTOR_DIR_CW);
    }

    if (s_motor_tmr == NULL) {
        s_motor_tmr = xTimerCreate("MID_MotorTmr",
                                   pdMS_TO_TICKS(MOTOR_TIMER_PERIOD_MS),
                                   pdTRUE,
                                   NULL,
                                   MID_Motor_TimerCallback);
        if (s_motor_tmr != NULL) {
            (void)xTimerStart(s_motor_tmr, 0);
        }
    }
}

void MID_Motor_ConfigChannel(uint8_t ch, const MID_Motor_Config_t *cfg)
{
    if (ch >= s_ch_count || cfg == NULL) {
        return;
    }

    bool sched = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched) {
        taskENTER_CRITICAL();
    }
    s_mot[ch].cfg = *cfg;
    if (s_mot[ch].cfg.max_permille > MID_MOTOR_DUTY_MAX_PERMILLE) {
        s_mot[ch].cfg.max_permille = MID_MOTOR_DUTY_MAX_PERMILLE;
    }
    if (s_mot[ch].cfg.min_permille > s_mot[ch].cfg.max_permille) {
        s_mot[ch].cfg.min_permille = s_mot[ch].cfg.max_permille;
    }
    if (s_mot[ch].cfg.max_level == 0u) {
        s_mot[ch].cfg.max_level = 1u;
    }
    if (sched) {
        taskEXIT_CRITICAL();
    }
}

uint16_t MID_Motor_LevelToPermille(uint8_t ch, uint16_t level)
{
    if (ch >= s_ch_count || level == 0u) {
        return 0u;
    }

    const MID_Motor_Config_t *cfg = &s_mot[ch].cfg;
    if (level >= cfg->max_level) {
        return cfg->max_permille;
    }
    if (level <= 1u || cfg->max_level <= 1u) {
        return cfg->min_permille;
    }

    uint32_t span = (uint32_t)(cfg->max_permille - cfg->min_permille);
    return (uint16_t)(cfg->min_permille +
                      (span * (uint32_t)(level - 1u)) / (uint32_t)(cfg->max_level - 1u));
}

void MID_Motor_RunPermille(uint8_t ch, uint16_t permille, MID_Motor_Dir_t dir)
{
    if (ch >= s_ch_count) {
        return;
    }
    if (permille > MID_MOTOR_DUTY_MAX_PERMILLE) {
        permille = MID_MOTOR_DUTY_MAX_PERMILLE;
    }
    if (permille == 0u) {
        MID_Motor_Stop(ch);
        return;
    }

    bool sched = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched) {
        taskENTER_CRITICAL();
    }

    MID_MotorCtrl_t *m = &s_mot[ch];
    m->target_permille = permille;
    m->target_dir      = dir;

    if (m->state == MOT_ST_UNLOCK_HOLD) {
        m->state = MOT_ST_DIR_WAIT_STOP;
    } else if (dir != m->curr_dir) {
        /* 方向改变：检查已停机时长是否满足死区，不足则强制 0% 补足死区 */
        if (m->state == MOT_ST_STOPPED && m->stop_ms >= m->cfg.dir_deadtime_ms) {
            m->curr_dir = dir;
            Motor_HwSetDir(ch, dir);
            Motor_HwSetDuty(ch, permille);
            m->state   = MOT_ST_RUNNING;
            m->run_ms  = 0u;
            m->stop_ms = 0u;
        } else {
            Motor_HwSetDuty(ch, 0u);
            m->state  = MOT_ST_DIR_WAIT_STOP;
            m->run_ms = 0u;
            if (m->wait_ms == 0u) {
                uint16_t remain = (m->stop_ms < m->cfg.dir_deadtime_ms)
                                      ? (uint16_t)(m->cfg.dir_deadtime_ms - m->stop_ms)
                                      : m->cfg.dir_deadtime_ms;
                m->wait_ms = (remain > 0u) ? remain : MOTOR_TIMER_PERIOD_MS;
            }
        }
    } else {
        if (m->state == MOT_ST_DIR_WAIT_STOP) {
            m->wait_ms = 0u;
        }
        Motor_HwSetDuty(ch, permille);
        if (m->state != MOT_ST_RUNNING) {
            m->run_ms  = 0u;
            m->stop_ms = 0u;
        }
        m->state = MOT_ST_RUNNING;
    }

    if (sched) {
        taskEXIT_CRITICAL();
    }
}

void MID_Motor_RunLevel(uint8_t ch, uint16_t level, MID_Motor_Dir_t dir)
{
    MID_Motor_RunPermille(ch, MID_Motor_LevelToPermille(ch, level), dir);
}

void MID_Motor_Stop(uint8_t ch)
{
    if (ch >= s_ch_count) {
        return;
    }

    bool sched = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched) {
        taskENTER_CRITICAL();
    }

    Motor_HwSetDuty(ch, 0u);
    s_mot[ch].target_permille = 0u;
    s_mot[ch].wait_ms         = 0u;
    s_mot[ch].run_ms          = 0u;
    if (s_mot[ch].state == MOT_ST_RUNNING) {
        s_mot[ch].stop_ms = 0u;
    }
    s_mot[ch].state = MOT_ST_STOPPED;

    if (sched) {
        taskEXIT_CRITICAL();
    }
}

void MID_Motor_RequestUnlock(uint8_t ch)
{
    if (ch >= s_ch_count) {
        return;
    }

    bool sched = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched) {
        taskENTER_CRITICAL();
    }

    Motor_HwSetDuty(ch, 0u);
    s_mot[ch].target_permille = 0u;
    s_mot[ch].run_ms          = 0u;
    s_mot[ch].stop_ms         = 0u;
    s_mot[ch].wait_ms         = s_mot[ch].cfg.unlock_hold_ms;
    s_mot[ch].state           = MOT_ST_UNLOCK_HOLD;

    if (sched) {
        taskEXIT_CRITICAL();
    }
}

void MID_Motor_AllOff(void)
{
    if (s_ops.emergency_stop_all != NULL) {
        s_ops.emergency_stop_all();
    } else {
        for (uint8_t i = 0u; i < s_ch_count; i++) {
            Motor_HwSetDuty(i, 0u);
        }
    }

    bool sched = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched) {
        taskENTER_CRITICAL();
    }
    for (uint8_t i = 0u; i < s_ch_count; i++) {
        if (s_mot[i].state == MOT_ST_RUNNING) {
            s_mot[i].stop_ms = 0u;
        }
        s_mot[i].target_permille = 0u;
        s_mot[i].wait_ms         = 0u;
        s_mot[i].run_ms          = 0u;
        s_mot[i].state           = MOT_ST_STOPPED;
    }
    if (sched) {
        taskEXIT_CRITICAL();
    }
}

bool MID_Motor_IsRunning(uint8_t ch)
{
    return (ch < s_ch_count) ? (s_mot[ch].state == MOT_ST_RUNNING) : false;
}

uint32_t MID_Motor_GetRunMs(uint8_t ch)
{
    return (ch < s_ch_count && s_mot[ch].state == MOT_ST_RUNNING) ? s_mot[ch].run_ms : 0u;
}

MID_Motor_Dir_t MID_Motor_GetDir(uint8_t ch)
{
    return (ch < s_ch_count) ? s_mot[ch].curr_dir : MID_MOTOR_DIR_CW;
}
