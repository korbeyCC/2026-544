#include "app_pid.h"
#include <stddef.h>

void APP_PID_Init(APP_PID_Handle_t *pid, float kp, float ki, float kd, float target, float out_max, float out_min, float iout_max)
{
    if (pid == NULL) return;

    pid->Kp       = kp;
    pid->Ki       = ki;
    pid->Kd       = kd;
    pid->Target   = target;
    pid->Out_Max  = out_max;
    pid->Out_Min  = out_min;
    pid->Iout_Max = iout_max;

    pid->Error[0] = pid->Error[1] = pid->Error[2] = 0.0f;
    pid->Pout     = pid->Iout = pid->Dout = 0.0f;
    pid->Out      = out_min;
}

float APP_PID_Calc(APP_PID_Handle_t *pid, float current_val)
{
    if (pid == NULL) return 0.0f;

    /* 计算当前偏差 */
    float error = pid->Target - current_val;

    /* 滚动历史误差 */
    pid->Error[2] = pid->Error[1];
    pid->Error[1] = pid->Error[0];
    pid->Error[0] = error;

    /* 比例项 */
    pid->Pout = pid->Kp * error;

    /* 积分项 (抗积分饱和) */
    pid->Iout += pid->Ki * error;
    if (pid->Iout > pid->Iout_Max) {
        pid->Iout = pid->Iout_Max;
    } else if (pid->Iout < -pid->Iout_Max) {
        pid->Iout = -pid->Iout_Max;
    }

    /* 微分项 (一阶差分) */
    pid->Dout = pid->Kd * (pid->Error[0] - pid->Error[1]);

    /* 总输出计算 */
    float out_val = pid->Pout + pid->Iout + pid->Dout;

    /* 输出限幅 */
    if (out_val > pid->Out_Max) {
        out_val = pid->Out_Max;
    } else if (out_val < pid->Out_Min) {
        out_val = pid->Out_Min;
    }

    pid->Out = out_val;
    return pid->Out;
}

void APP_PID_Clear(APP_PID_Handle_t *pid)
{
    if (pid == NULL) return;
    pid->Error[0] = pid->Error[1] = pid->Error[2] = 0.0f;
    pid->Iout     = 0.0f;
    pid->Out      = pid->Out_Min;
}

void APP_PID_SetTarget(APP_PID_Handle_t *pid, float new_target)
{
    if (pid == NULL) return;
    pid->Target = new_target;
}

void APP_PID_SetKp(APP_PID_Handle_t *pid, float kp)
{
    if (pid == NULL) return;
    pid->Kp = kp;
}

void APP_PID_SetKi(APP_PID_Handle_t *pid, float ki)
{
    if (pid == NULL) return;
    pid->Ki = ki;
}

void APP_PID_SetKd(APP_PID_Handle_t *pid, float kd)
{
    if (pid == NULL) return;
    pid->Kd = kd;
}
