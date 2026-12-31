#include "main.h"
#include "attitude.h"
#include "bsp_imu.h"
#include "uart.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

#include <math.h>
#include <stdio.h>

#define ATT_DT              (1.0f / (float)ATT_UPDATE_HZ)
#define ATT_TASK_MS         (1000U / ATT_UPDATE_HZ)

#define ATT_DEG2RAD         0.0174532925f
#define ATT_RAD2DEG         57.2957795f

#define ATT_ACC_MIN         0.5f    //小于 0.5g 认为不可信
#define ATT_ACC_MAX         1.5f    // 大于 1.5g 说明在加速运动，不做修正
#define ATT_INT_MAX         0.5f    //积分限幅，单位 rad/s

#define ATT_PRINT_MS        100U    // 串口输出周期：10Hz

/* 四元数：机体系 -> 世界系 */
static float q0 = 1.0f;
static float q1 = 0.0f;
static float q2 = 0.0f;
static float q3 = 0.0f;

/* 陀螺零偏积分 */
static float ix = 0.0f;
static float iy = 0.0f;
static float iz = 0.0f;

/* 上电静态校准得到的陀螺零偏，单位 °/s */
static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;

static attitude_t attitude_now;

/* 测频率用的统计量 */
static uint32_t stat_window_cycles;
static uint32_t stat_count;
static uint32_t stat_sum_cycles;
static uint32_t stat_max_cycles;

static float clampf(float v, float min, float max)
{
    if (v < min) return min;
    if (v > max) return max;
    return v;
}

/* Mahony 互补滤波：用加速度计修正陀螺积分得到的姿态
 * gx/gy/gz 单位 rad/s，ax/ay/az 单位 g */
static void mahony_update(float gx, float gy, float gz,
                          float ax, float ay, float az, float dt)
{
    float norm;
    float vx, vy, vz;
    float ex = 0.0f, ey = 0.0f, ez = 0.0f;
    float half_dt = 0.5f * dt;
    float nq0, nq1, nq2, nq3;

    norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm > ATT_ACC_MIN && norm < ATT_ACC_MAX)
    {
        ax /= norm;
        ay /= norm;
        az /= norm;

        /* 把当前四元数预测的重力方向转到机体系 */
        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* 测量重力方向与预测重力方向的误差 */
        ex = ay * vz - az * vy;
        ey = az * vx - ax * vz;
        ez = ax * vy - ay * vx;

        /* 积分误差，估计陀螺零偏 */
        ix += ATT_KI * ex * dt;
        iy += ATT_KI * ey * dt;
        iz += ATT_KI * ez * dt;
        ix = clampf(ix, -ATT_INT_MAX, ATT_INT_MAX);
        iy = clampf(iy, -ATT_INT_MAX, ATT_INT_MAX);
        iz = clampf(iz, -ATT_INT_MAX, ATT_INT_MAX);

        /* 用误差修正角速度 */
        gx += ATT_KP * ex + ix;
        gy += ATT_KP * ey + iy;
        gz += ATT_KP * ez + iz;
    }

    /* 一阶龙格库塔更新四元数 */
    nq0 = q0 + half_dt * (-q1 * gx - q2 * gy - q3 * gz);
    nq1 = q1 + half_dt * ( q0 * gx + q2 * gz - q3 * gy);
    nq2 = q2 + half_dt * ( q0 * gy - q1 * gz + q3 * gx);
    nq3 = q3 + half_dt * ( q0 * gz + q1 * gy - q2 * gx);

    norm = sqrtf(nq0 * nq0 + nq1 * nq1 + nq2 * nq2 + nq3 * nq3);
    if (norm > 0.0f)
    {
        q0 = nq0 / norm;
        q1 = nq1 / norm;
        q2 = nq2 / norm;
        q3 = nq3 / norm;
    }
}

/* 四元数转欧拉角，单位 ° */
static void quat_to_euler(float *roll, float *pitch, float *yaw)
{
    float sinp;

    *roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                   1.0f - 2.0f * (q1 * q1 + q2 * q2)) * ATT_RAD2DEG;

    sinp = 2.0f * (q0 * q2 - q3 * q1);
    sinp = clampf(sinp, -1.0f, 1.0f);
    *pitch = asinf(sinp) * ATT_RAD2DEG;

    *yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                  1.0f - 2.0f * (q2 * q2 + q3 * q3)) * ATT_RAD2DEG;
}

/* 上电时保持静止，采样一段时间求平均作为陀螺零偏 */
#define ATT_GYRO_CALIB_SAMPLES  500U

static void gyro_calibrate(void)
{
    float sx = 0.0f, sy = 0.0f, sz = 0.0f;
    uint32_t n = 0U;
    uint32_t fail = 0U;

    for (uint32_t i = 0U; i < ATT_GYRO_CALIB_SAMPLES; i++)
    {
        float gx, gy, gz;

        if (imu_read_gyro(&gx, &gy, &gz) == IMU_OK)
        {
            sx += gx;
            sy += gy;
            sz += gz;
            n++;
        }
        else
        {
            fail++;
            if (fail > 10U)
                break;
        }

        osDelay(1U);
    }

    if (n > 0U)
    {
        gyro_bias_x = sx / (float)n;
        gyro_bias_y = sy / (float)n;
        gyro_bias_z = sz / (float)n;
    }
}

void attitude_init(void)
{
    q0 = 1.0f;
    q1 = 0.0f;
    q2 = 0.0f;
    q3 = 0.0f;

    ix = 0.0f;
    iy = 0.0f;
    iz = 0.0f;

    gyro_bias_x = 0.0f;
    gyro_bias_y = 0.0f;
    gyro_bias_z = 0.0f;
    gyro_calibrate();

    attitude_now.roll = 0.0f;
    attitude_now.pitch = 0.0f;
    attitude_now.yaw = 0.0f;
    attitude_now.rate_hz = 0.0f;
    attitude_now.update_us = 0.0f;
    attitude_now.update_us_max = 0.0f;

    stat_window_cycles = 0;
    stat_count = 0;
    stat_sum_cycles = 0;
    stat_max_cycles = 0;

    /* 使能 DWT 周期计数器，用来测真实更新频率和耗时 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void attitude_update(void)
{
    imu_data_t imu;
    uint32_t t0 = DWT->CYCCNT;
    uint32_t now;
    uint32_t used;
    float roll, pitch, yaw;

    if (imu_read(&imu) == IMU_OK)
    {
        mahony_update((imu.gyro_x - gyro_bias_x) * ATT_DEG2RAD,
                      (imu.gyro_y - gyro_bias_y) * ATT_DEG2RAD,
                      (imu.gyro_z - gyro_bias_z) * ATT_DEG2RAD,
                      imu.acc_x, imu.acc_y, imu.acc_z,
                      ATT_DT);

        quat_to_euler(&roll, &pitch, &yaw);
        attitude_now.roll = roll;
        attitude_now.pitch = pitch;
        attitude_now.yaw = yaw;
    }

    now = DWT->CYCCNT;
    used = now - t0;

    /* 统计 1s 内的平均更新频率、平均耗时和最大耗时 */
    stat_count++;
    stat_sum_cycles += used;
    if (used > stat_max_cycles)
        stat_max_cycles = used;

    if ((uint32_t)(now - stat_window_cycles) >= SystemCoreClock)
    {
        uint32_t elapsed = now - stat_window_cycles;
        float cycles_per_us = (float)SystemCoreClock / 1000000.0f;

        attitude_now.rate_hz = (float)stat_count * (float)SystemCoreClock / (float)elapsed;
        attitude_now.update_us = (float)stat_sum_cycles / (float)stat_count / cycles_per_us;
        attitude_now.update_us_max = (float)stat_max_cycles / cycles_per_us;

        stat_window_cycles = now;
        stat_count = 0;
        stat_sum_cycles = 0;
        stat_max_cycles = 0;
    }
}

void attitude_get(attitude_t *att)
{
    if (att == 0)
        return;

    taskENTER_CRITICAL();
    *att = attitude_now;
    taskEXIT_CRITICAL();
}

static void attitude_task(void *argument)
{
    uint32_t tick;

    (void)argument;

    attitude_init();
    tick = osKernelGetTickCount();

    for (;;)
    {
        attitude_update();
        tick += ATT_TASK_MS;
        osDelayUntil(tick);
    }
}

static void attitude_output_task(void *argument)
{
    attitude_t att;
    char line[128];
    int n;

    (void)argument;

    for (;;)
    {
        attitude_get(&att);

        n = snprintf(line, sizeof(line),
                     "roll=%.2f pitch=%.2f yaw=%.2f rate=%.1f update_us=%.1f max_us=%.1f\r\n",
                     att.roll, att.pitch, att.yaw,
                     att.rate_hz, att.update_us, att.update_us_max);

        if (n > 0)
        {
            if (n >= (int)sizeof(line))
                n = (int)sizeof(line) - 1;
            bsp_uart_send(E_UART_10, (const uint8_t *)line, (uint32_t)n);
        }

        osDelay(ATT_PRINT_MS);
    }
}

static const osThreadAttr_t attitude_update_attr = {
    .name = "attitude",
    .stack_size = 256 * 4,
    .priority = (osPriority_t)osPriorityHigh,
};

static const osThreadAttr_t attitude_output_attr = {
    .name = "attitude_out",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityLow,
};

void attitude_start(void)
{
    osThreadNew(attitude_task, NULL, &attitude_update_attr);
    osThreadNew(attitude_output_task, NULL, &attitude_output_attr);
}
