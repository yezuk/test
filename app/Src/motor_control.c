#include "motor_control.h"
#include "gm6020.h"
#include "pid.h"
#include "dr16.h"
#include "stm32h7xx_hal.h"
#include <stddef.h>

#define MOTOR_RPM_MAX        200.0f
#define MOTOR_STICK_MAX      660.0f
#define MOTOR_DEAD           30
#define MOTOR_FB_TIMEOUT_MS  50U
#define MOTOR_CURRENT_MAX    1.0f

extern gm6020_t m1;

static PID_TypeDef speed_pid;
static motor_state_t state = MOTOR_STATE_DISABLED;
static bool arm_ready;//使能预备标志
static motor_status_t status;

/* 四个摇杆都回中才允许重新使能 */
static bool sticks_centered(const dr16_state_t *rc)
{
    return (rc->ch0 > -MOTOR_DEAD && rc->ch0 < MOTOR_DEAD) &&
           (rc->ch1 > -MOTOR_DEAD && rc->ch1 < MOTOR_DEAD) &&
           (rc->ch2 > -MOTOR_DEAD && rc->ch2 < MOTOR_DEAD) &&
           (rc->ch3 > -MOTOR_DEAD && rc->ch3 < MOTOR_DEAD);
}


static float stick_to_target(int16_t stick)
{
    float v;

    if (stick > -MOTOR_DEAD && stick < MOTOR_DEAD) {
        return 0.0f;
    }

    v = (float)stick / MOTOR_STICK_MAX;
    if (v > 1.0f)  v = 1.0f;
    if (v < -1.0f) v = -1.0f;
    return v * MOTOR_RPM_MAX;
}

void motor_control_init(void)
{
    PID_Init(&speed_pid, 0.001f, 0.0001f, 0.0f, MOTOR_CURRENT_MAX, 500.0f);

    state = MOTOR_STATE_DISABLED;
    arm_ready = false;

    status.state = MOTOR_STATE_DISABLED;
    status.target_rpm = 0.0f;
    status.actual_rpm = 0.0f;
    status.current_cmd = 0.0f;
    status.rc_online = false;
    status.motor_online = false;

    gm6020_set_current(&m1, 0.0f);
    (void)gm6020_flush(&m1);
}

void motor_control_update(void)
{
    dr16_state_t rc;
    bool rc_online;
    bool fb_online;
    bool center;
    uint32_t now;
    float target = 0.0f;
    float actual = (float)m1.speed_rpm;
    float current_cmd = 0.0f;

    dr16_update();

    rc_online = dr16_get_state(&rc);
    now = HAL_GetTick();
    fb_online = m1.online && ((now - m1.last_rx_tick) <= MOTOR_FB_TIMEOUT_MS);//判断电机反馈是否超时
    center = rc_online && sticks_centered(&rc);

    if (!fb_online) {
        state = MOTOR_STATE_FAULT;
        arm_ready = false;
    } else if (!rc_online) {
        state = MOTOR_STATE_RC_LOST;
        arm_ready = false;
    } else {
        if (state == MOTOR_STATE_FAULT || state == MOTOR_STATE_RC_LOST) {
            state = MOTOR_STATE_DISABLED;
            arm_ready = false;
        }

        if (state == MOTOR_STATE_DISABLED) {
            if (rc.sw_right != DR16_SW_UP) {
                arm_ready = center;
            } else if (arm_ready && center) {
                state = MOTOR_STATE_RUN;
                arm_ready = false;
            } else {
                arm_ready = false;
            }
        } else if (state == MOTOR_STATE_RUN && rc.sw_right != DR16_SW_UP) {
            state = MOTOR_STATE_DISABLED;
            arm_ready = false;
        }
    }

    if (state == MOTOR_STATE_RUN) {
        target = stick_to_target(rc.ch3);
        current_cmd = PID_Calc(&speed_pid, target, actual);
        gm6020_set_current(&m1, current_cmd);
    } else {
        PID_Reset(&speed_pid);
        gm6020_set_current(&m1, 0.0f);
    }
    (void)gm6020_flush(&m1);

    status.state = state;
    status.target_rpm = target;
    status.actual_rpm = actual;
    status.current_cmd = current_cmd;
    status.rc_online = rc_online;
    status.motor_online = fb_online;
}

void motor_control_get_status(motor_status_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = status;
}
