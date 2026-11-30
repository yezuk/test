//
// Created by shengye on 2026/11/30.
//
#include "bmi088_reg.h"
#include "gpio.h"
#include "spi.h"
#include "bsp_imu.h"
#define SPI_PORT hspi2

#define ACCEL_CS_LOW()                                                      \
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_0, GPIO_PIN_RESET)
#define ACCEL_CS_HIGH()                                                     \
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_0, GPIO_PIN_SET)

#define GYRO_CS_LOW()                                                       \
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3, GPIO_PIN_RESET)
#define GYRO_CS_HIGH()                                                      \
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3, GPIO_PIN_SET)
