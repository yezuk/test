//
// Created by shengye on 2026/12/30.
//

#ifndef INC_32H723_MOTOR_CONTROL_H
#define INC_32H723_MOTOR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

//电机控制状态
typedef enum {
    MOTOR_STATE_DISABLED = 0,   // 未使能，安全停机
    MOTOR_STATE_RUN,            // 已使能，速度闭环
    MOTOR_STATE_RC_LOST,        // 遥控器失联
    MOTOR_STATE_FAULT,          // 电机反馈超时/故障
} motor_state_t;

typedef struct {
    motor_state_t state;
    float target_rpm;       // 目标转速
    float actual_rpm;       // 实际转速
    float current_cmd;      // PID 输出电流，单位 A
    bool  rc_online;        // 遥控器在线
    bool  motor_online;     // 电机反馈在线
} motor_status_t;

void motor_control_init(void);
void motor_control_update(void);   // 1 ms 调用一次
void motor_control_get_status(motor_status_t *out);
#endif //INC_32H723_MOTOR_CONTROL_H
