//
// Created by shengye on 2026/11/13.
//
#include "../Inc/buzzer.h"
#include "stm32h7xx_hal.h"
#include "tim.h"

/* 音调编号 */
#define V0  0
#define L1  1
#define L1_ 2
#define L2  3
#define L2_ 4
#define L3  5
#define L4  6
#define L4_ 7
#define L5  8
#define L5_ 9
#define L6  10
#define L6_ 11
#define L7  12

#define M1  13
#define M1_ 14
#define M2  15
#define M2_ 16
#define M3  17
#define M4  18
#define M4_ 19
#define M5  20
#define M5_ 21
#define M6  22
#define M6_ 23
#define M7  24

#define H1  25
#define H1_ 26
#define H2  27
#define H2_ 28
#define H3  29
#define H4  30
#define H4_ 31
#define H5  32
#define H5_ 33
#define H6  34
#define H6_ 35
#define H7  36

/* 音乐速度 BPM，4 个时值单位 = 一个四分音符 */
#define MUSIC_BPM       70U
#define MUSIC_UNIT_MS   (60000U / MUSIC_BPM / 4U)

/* 音调表：下标对应上面的音符编号，数值是 1 MHz 定时器的 ARR 值 */
static const uint16_t tone[] = {
    0,
    3817,3610,3401,3215,3030,2865,2703,2551,2410,2272,2146,2024,
    1912,1805,1703,1608,1517,1432,1351,1275,1203,1136,1073,1012,
    956,902,851,803,758,715,676,637,602,568,536,506,100
};

/* 简谱表：音符,时值,音符,时值,...，最后用 0xFF 结束 */
static const uint16_t Music[] = {
    /* 孤独摇滚 吉他与孤独与蓝色星球（70） */
    H1,2,M7,2,M6,2,M7,4,M1,2,M2,2,M3,4,M1,4,L7,4,L7,2,L7,4,
    H1,2,M7,2,M6,2,M7,4,M2,2,M3,4,M1,2,M5,4,M6,2,M5,4,
    H1,2,M7,2,M6,2,M7,4,M1,2,M2,2,M3,4,M1,4,L7,4,L7,2,L7,4,
    H2,4,H3,4,M6,4,H1,2,H2,4,H3,4,H5,4,H3,4,
    H6,4,H5,4,H2,2,H3,4,H3,4,M6,4,M5,2,M6,4,M6,4,

    M6,4,M6,2,M6,2,M6,2,M5,2,M5,2,M5,2,M3,4,M5,4,M3,4,M5,4,M3,6,
    M5,2,M3,6,M5,2,M3,6,M5,2,M3,6,M2,2,M1,10,
    M1,4,H1,4,M7,4,M5,4,M3,4,M2,4,M3,4,M2,4,M1,4,M3,6,M3,2,M2,8,

    M6,4,M6,2,M6,2,M6,2,M5,2,M5,2,M5,2,M3,4,M5,4,M3,4,M5,4,M3,6,
    M5,2,M3,6,M5,2,M3,6,M5,2,M3,6,M2,2,M1,10,
    M1,4,H1,4,M7,4,M5,4,M3,4,M2,4,M3,4,M2,4,M1,4,M3,6,M4,2,M2,8,

    M2,6,M1,2,M1,6,M1,2,M2,6,M1,2,M1,6,M1,2,M2,4,M1,4,M2,4,M5,4,M2,6,M1,2,M1,4,M1,6,
    M1,2,M2,6,M1,2,M1,4,M1,4,M2,6,M1,2,M1,4,M1,4,M2,4,M1,4,M2,4,M5,4,M6,4,M5,2,M5,2,M5,2,
    M5,2,M6,6,M5,2,M5,4,M5,4,M6,6,M5,2,M5,4,M5,4,M6,4,M5,4,M6,4,H1,4,M7,4,M5,4,M3,4,
    M5,4,M1,12,M3,4,M2,2,M1,2,M1,6,M2,4,M3,6,M2,2,M2,8,M4,6,M3,2,M3,12,

    H1,4,M7,4,M5,4,M5,2,M6,2,M6,4,M5,2,M6,2,M6,4,M7,4,H1,4,H2,4,M7,4,M7,4,H1,4,M7,4,M5,4,M3,4,
    M3,4,M6,2,M5,2,M3,2,M1,2,M2,2,M3,4,M1,2,M2,2,M3,2,M1,4,M2,2,M3,2,M1,4,M2,2,M3,2,M5,2,M3,2,M2,4,M3,4,M2,4,M1,4,M3,8,
    M6,4,M5,4,M5,2,M6,2,M6,4,M5,2,M6,2,M6,4,M7,4,H1,4,H2,4,M7,4,M5,4,H4,6,H3,2,H3,4,
    H1,4,H2,4,H3,4,H4,2,H3,2,H3,2,H2,2,H1,2,M7,2,M7,4,M6,2,M7,2,M7,4,H1,2,H1,4,H1,16,V0,8,
    H1,4,H2,4,H3,4,H4,2,H3,2,H3,2,H2,2,H1,2,M7,8,V0,2,M5,2,M7,4,H1,4,

    /* 结束标志位 */
    V0,16,0xFF
};

/* 设置一个音调，note 为 V0 时停止发声 */
static void buzzer_set_note(uint16_t note)
{
    if (note == V0 || note >= (sizeof(tone) / sizeof(tone[0]))) {
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
        return;
    }

    __HAL_TIM_SET_AUTORELOAD(&htim12, tone[note] - 1U);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, tone[note] / 2U);
}

/* TIM12 时钟 192 MHz，PSC=191 后得到 1 MHz，tone[] 才能直接用 */
void buzzer_init(void)
{
    __HAL_TIM_SET_PRESCALER(&htim12, 191U);
    __HAL_TIM_SET_AUTORELOAD(&htim12, 65535U);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
}

void warning_buzzer(void)
{
    uint8_t i;

    buzzer_init();
    for (i = 0U; i < 3U; i++) {
        buzzer_set_note(H1);
        HAL_Delay(100);
        buzzer_set_note(V0);
        HAL_Delay(100);
    }
}

/* 阻塞式播放，不要在 1 ms 电机控制任务里调用 */
void buzzer_play_music(void)
{
    uint32_t i;
    uint32_t count = sizeof(Music) / sizeof(Music[0]);

    buzzer_init();
    for (i = 0U; i + 1U < count; i += 2U) {
        uint16_t note = Music[i];
        uint16_t duration = Music[i + 1U];

        if (note == 0xFFU) {
            break;
        }

        buzzer_set_note(note);
        HAL_Delay((uint32_t)duration * MUSIC_UNIT_MS);
    }

    buzzer_set_note(V0);
}
