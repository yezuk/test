//
// Created by shengye on 2026/12/28.
//

#ifndef INC_32H723_PID_H
#define INC_32H723_PID_H

#endif //INC_32H723_PID_H
typedef struct {
    float Kp, Ki, Kd;
    float Target, Actual;
    float Error0, Error1, ErrorInt;
    float Out;
    float OutMax, OutMin;   // 控制输出限幅
    float IntMax, IntMin;   // 积分限幅
} PID_TypeDef;
//初始化 ---------------要根据电流电压换限幅！！！！
void  PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
               float out_max, float int_max);

void  PID_SetTunings(PID_TypeDef *pid, float kp, float ki, float kd);
//清零积分和历史误差
void  PID_Reset(PID_TypeDef *pid);

float PID_Calc(PID_TypeDef *pid, float target, float actual);

