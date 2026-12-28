#include <stdint.h>
#include "pid.h"

//清零积分和历史误差
void PID_Reset(PID_TypeDef *pid)
{
    pid->Target = 0.0f;
    pid->Actual = 0.0f;
    pid->Error0 = 0.0f;
    pid->Error1 = 0.0f;
    pid->ErrorInt = 0.0f;
    pid->Out = 0.0f;
}

// 初始化
void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float out_max, float int_max)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->OutMax = out_max;
    pid->OutMin = -out_max;
    pid->IntMax = int_max;
    pid->IntMin = -int_max;
    PID_Reset(pid);
}

void PID_SetTunings(PID_TypeDef *pid, float kp, float ki, float kd)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
}

float PID_Calc(PID_TypeDef *pid, float target, float actual)
{
    pid->Target = target;
    pid->Actual = actual;

    pid->Error1 = pid->Error0;
    pid->Error0 = pid->Target - pid->Actual;

    if (pid->Ki != 0.0f) {
        pid->ErrorInt += pid->Error0;
        if (pid->ErrorInt > pid->IntMax) pid->ErrorInt = pid->IntMax;
        if (pid->ErrorInt < pid->IntMin) pid->ErrorInt = pid->IntMin;
    } else {
        pid->ErrorInt = 0.0f;
    }

    pid->Out = pid->Kp * pid->Error0
             + pid->Ki * pid->ErrorInt
             + pid->Kd * (pid->Error0 - pid->Error1);

    if (pid->Out > pid->OutMax) pid->Out = pid->OutMax;
    if (pid->Out < pid->OutMin) pid->Out = pid->OutMin;

    return pid->Out;
}