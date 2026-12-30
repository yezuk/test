#ifndef INC_32H723_ATTITUDE_H
#define INC_32H723_ATTITUDE_H

#include <stdint.h>

/* 姿态更新频率：任务周期和积分 dt 都由它决定 */
#define ATT_UPDATE_HZ      1000U

/* Mahony 参数：Kp 越大越相信加速度计，Ki 用来估计陀螺零偏 */
#define ATT_KP             2.0f
#define ATT_KI             0.01f

typedef struct
{
    float roll;         /* 单位: ° */
    float pitch;        /* 单位: ° */
    float yaw;          /* 单位: °，没有磁力计会缓慢漂移 */
    float rate_hz;      /* 实测更新频率 */
    float update_us;    /* 每次更新平均耗时（含 SPI 读取和滤波） */
    float update_us_max;/* 1s 内最大更新耗时 */
} attitude_t;

void attitude_init(void);

/* 读一次 IMU 并更新一次姿态，调用周期必须是 1 / ATT_UPDATE_HZ 秒 */
void attitude_update(void);

/* 取最近一次姿态数据，可被其它任务调用 */
void attitude_get(attitude_t *att);

/* 创建两个任务：1kHz 姿态更新 + 10Hz 串口输出 */
void attitude_start(void);

#endif //INC_32H723_ATTITUDE_H
