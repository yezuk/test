#ifndef INC_32H723_BSP_IMU_H
#define INC_32H723_BSP_IMU_H

#include <stdint.h>

#define IMU_OK            0
#define IMU_ERR_ACC_ID    1   
#define IMU_ERR_GYRO_ID   2
#define IMU_ERR_SPI       3

/* 单位换算系数 = 量程 / 32768，必须与 bsp_imu.c 初始化时写入的量程寄存器一致 */
#define IMU_ACC_RANGE_G      6.0f
#define IMU_GYRO_RANGE_DPS   2000.0f
typedef struct
{
    float acc_x;    /* 单位: g    (1 g = 9.80665 m/s^2) */
    float acc_y;
    float acc_z;
    float gyro_x;   /* 单位: °/s  */
    float gyro_y;
    float gyro_z;
} imu_data_t;

/* 初始化（软复位、自检 ID、设置量程/带宽/输出速率），返回 IMU_OK 表示成功 */
uint8_t imu_init(void);

/* 读三轴加速度，单位 g */
uint8_t imu_read_accel(float *x, float *y, float *z);

/* 读三轴角速度，单位 °/s */
uint8_t imu_read_gyro(float *x, float *y, float *z);

/* 一次读出加速度 + 角速度 */
uint8_t imu_read(imu_data_t *data);

#endif //INC_32H723_BSP_IMU_H
