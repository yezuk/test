//
// Created by shengye on 2026/11/13.
//
#include "../Inc/buzzer.h"
#include "stm32h7xx_hal.h"
#include "tim.h"
void warning_buzzer()
    {
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 6500);
    HAL_Delay(100);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0);
    HAL_Delay(100);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 6500);
    HAL_Delay(100);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0);
    HAL_Delay(100);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 6500);
    HAL_Delay(100);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0);
    }