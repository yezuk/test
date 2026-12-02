//
// Created by shengye on 2026/11/30.
//
#include "bmi088_reg.h"
#include "gpio.h"
#include "spi.h"
#include "bsp_imu.h"

/* 加速度计和陀螺仪共用一条 SPI：SPI2
 * 注意：片选由板级/上层负责，本文件只做 SPI 收发。
 *       若改为软件片选，在 acc_xfer / gyro_xfer 里操作：
 *       加速度计 CS -> PC0，陀螺仪 CS -> PC3 */
#define IMU_SPI        (&hspi2)
#define IMU_TIMEOUT    100     /* ms */

// 单次读写的最大数据长度//
#define IMU_BUF_MAX    6

#define ACCEL_CS_LOW()                                                      \
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_0, GPIO_PIN_RESET)
#define ACCEL_CS_HIGH()                                                     \
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_0, GPIO_PIN_SET)
#define GYRO_CS_LOW()                                                       \
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3, GPIO_PIN_RESET)
#define GYRO_CS_HIGH()                                                      \
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3, GPIO_PIN_SET)

/* 加速度计：读时先发 "reg|0x80 + 1 字节 dummy"，写时发 "reg & 0x7F + 数据" */
static uint8_t acc_read(uint8_t reg, uint8_t *buf, uint8_t len)
{
    ACCEL_CS_LOW();
    uint8_t tx[2 + IMU_BUF_MAX] = {0};
    uint8_t rx[2 + IMU_BUF_MAX] = {0};
    uint8_t i;

    if (len == 0|| len > IMU_BUF_MAX)
        return IMU_ERR_SPI;

    tx[0] = reg | 0x80;
    if (HAL_SPI_TransmitReceive(IMU_SPI, tx, rx, (uint16_t)(len + 2), IMU_TIMEOUT) != HAL_OK)
        return IMU_ERR_SPI;

    for (i = 0; i < len; i++)
        buf[i] = rx[2 + i];
    ACCEL_CS_HIGH();
    return IMU_OK;
}

static uint8_t acc_write(uint8_t reg, uint8_t val)
{
    ACCEL_CS_LOW();
    uint8_t tx[2];

    tx[0] = reg & 0x7F;
    tx[1] = val;
    if (HAL_SPI_Transmit(IMU_SPI, tx, 2, IMU_TIMEOUT) != HAL_OK)
        return IMU_ERR_SPI;

    ACCEL_CS_HIGH();
    return IMU_OK;
}

static uint8_t gyro_read(uint8_t reg, uint8_t *buf, uint8_t len)
{
   GYRO_CS_LOW();
    uint8_t tx[1 + IMU_BUF_MAX] = {0};
    uint8_t rx[1 + IMU_BUF_MAX] = {0};
    uint8_t i;

    if (len == 0U || len > IMU_BUF_MAX)
        return IMU_ERR_SPI;

    tx[0] = reg | 0x80;
    if (HAL_SPI_TransmitReceive(IMU_SPI, tx, rx, (uint16_t)(len + 1), IMU_TIMEOUT) != HAL_OK)
        return IMU_ERR_SPI;

    for (i = 0U; i < len; i++)
        buf[i] = rx[1 + i];
   GYRO_CS_HIGH();
    return IMU_OK;
}

static uint8_t gyro_write(uint8_t reg, uint8_t val)
{  GYRO_CS_LOW();
    uint8_t tx[2];

    tx[0] = reg & 0x7F;
    tx[1] = val;
    if (HAL_SPI_Transmit(IMU_SPI, tx, 2, IMU_TIMEOUT) != HAL_OK)
        return IMU_ERR_SPI;
GYRO_CS_HIGH();
    return IMU_OK;
}

/* 把 6 字节小端数据（L 在前）拼成三轴 int16 */
static void imu_parse(const uint8_t *buf, float *x, float *y, float *z, float sens)
{
    int16_t raw[3];
//???
    raw[0] = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    raw[1] = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    raw[2] = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

    *x = (float)raw[0] * sens;
    *y = (float)raw[1] * sens;
    *z = (float)raw[2] * sens;
}

uint8_t imu_init(void)
{
    uint8_t id = 0;

    /* ---- 加速度计 ---- */
    acc_write(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
    HAL_Delay(50);          /* 复位后等待，期间不能访问寄存器 */

    /* 软复位后加速度计接口回到 I2C 模式，第一次 SPI 读用于切到 SPI 模式，结果丢弃 */
    acc_read(BMI088_ACC_CHIP_ID, &id, 1);
    HAL_Delay(1);

    if (acc_read(BMI088_ACC_CHIP_ID, &id, 1) != IMU_OK || id != BMI088_ACC_CHIP_ID_VALUE)
        return IMU_ERR_ACC_ID;

    acc_write(BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON);
    HAL_Delay(50);

    acc_write(BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE);
    HAL_Delay(5);           /* 从 suspend 切到 active 需要 5ms */

    /* 加速度计输出速率 100Hz，带宽 normal */
    acc_write(BMI088_ACC_CONF, BMI088_ACC_CONF_MUST_Set | BMI088_ACC_NORMAL | BMI088_ACC_100_HZ);
    HAL_Delay(5);

    acc_write(BMI088_ACC_RANGE, BMI088_ACC_RANGE_6G);   /* ±6g */
    HAL_Delay(1);

    gyro_write(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
    HAL_Delay(30);

    if (gyro_read(BMI088_GYRO_CHIP_ID, &id, 1U) != IMU_OK || id != BMI088_GYRO_CHIP_ID_VALUE)
        return IMU_ERR_GYRO_ID;

    gyro_write(BMI088_GYRO_RANGE, BMI088_GYRO_2000);    /* ±2000°/s */
    HAL_Delay(1);

    /* 输出速率 1000Hz，带宽 116Hz */
    gyro_write(BMI088_GYRO_BANDWIDTH, BMI088_GYRO_BANDWIDTH_MUST_Set | BMI088_GYRO_1000_116_HZ);
    HAL_Delay(1);

    gyro_write(BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE);
    HAL_Delay(30);          /* 从 suspend 唤醒需要 30ms */

    return IMU_OK;
}


uint8_t imu_read_accel(float *x, float *y, float *z)
{
    uint8_t buf[6];

    if (x == 0 || y == 0 || z == 0)
        return IMU_ERR_SPI;

    if (acc_read(BMI088_ACCEL_XOUT_L, buf, 6U) != IMU_OK)
        return IMU_ERR_SPI;

    /* ±6g 时 1 LSB = 6 / 32768 g */
    imu_parse(buf, x, y, z, IMU_ACC_RANGE_G / 32768.0f);

    return IMU_OK;
}

uint8_t imu_read_gyro(float *x, float *y, float *z)
{
    uint8_t buf[6];

    if (x == 0 || y == 0 || z == 0)
        return IMU_ERR_SPI;

    if (gyro_read(BMI088_GYRO_X_L, buf, 6U) != IMU_OK)
        return IMU_ERR_SPI;

    /* ±2000°/s 时 1 LSB = 2000 / 32768 °/s */
    imu_parse(buf, x, y, z, IMU_GYRO_RANGE_DPS / 32768.0f);

    return IMU_OK;
}

uint8_t imu_read(imu_data_t *data)
{
    if (data == 0)
        return IMU_ERR_SPI;

    if (imu_read_accel(&data->acc_x, &data->acc_y, &data->acc_z) != IMU_OK)
        return IMU_ERR_SPI;

    return imu_read_gyro(&data->gyro_x, &data->gyro_y, &data->gyro_z);
}
