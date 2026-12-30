/**
  ******************************************************************************
  * @file    ws2812_h723.c
  * @brief   WS2812 单灯珠驱动（STM32H723VGTx + SPI1）
  *
  *   一帧 = 24bit 数据展开成 72 个 SPI bit（9 字节）+ 120 字节 0x00 复位，
  *   一次 HAL_SPI_Transmit 发完，SCK 固定 3.125MHz。
  ******************************************************************************
  */

#include "ws2812_h723.h"
#include <string.h>

#include "cmsis_os2.h"

#define RESET_BYTES     120u                        /* 120 x 8 / 3.125MHz ≈ 307us */
#define DATA_BYTES      9u                          /* 24bit x 3bit / 8           */
#define FRAME_BYTES     (DATA_BYTES + RESET_BYTES)

static SPI_HandleTypeDef *hspi_ = NULL;
static uint8_t  frame_[FRAME_BYTES];
static uint8_t  rgb_[3]  = { 0u, 0u, 0u };
static uint8_t  bright_  = 255u;

/** 按亮度缩放单通道，四舍五入；bright 为 255 时结果等于原值 */
static uint8_t scale(uint8_t v)
{
    return (uint8_t)(((uint16_t)v * (uint16_t)bright_ + 127u) / 255u);
}

/** 把一个字节展开成 SPI 位流：0 -> 100，1 -> 110，高位先发 */
static void push_byte(uint16_t *pos, uint8_t val)
{
    int i, j;

    for (i = 7; i >= 0; i--) {
        uint8_t pat = (((val >> (unsigned)i) & 1u) != 0u) ? 0x6u : 0x4u;

        for (j = 2; j >= 0; j--) {
            if (((pat >> (unsigned)j) & 1u) != 0u) {
                frame_[*pos >> 3] |= (uint8_t)(0x80u >> (*pos & 7u));
            }
            (*pos)++;
        }
    }
}

void ws2812_init(SPI_HandleTypeDef *hspi)
{
    hspi_   = hspi;
    rgb_[0] = 0u;
    rgb_[1] = 0u;
    rgb_[2] = 0u;
    bright_ = 255u;
    (void)ws2812_show();
}

void ws2812_set_brightness(uint8_t brightness)
{
    bright_ = brightness;
}

void ws2812_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    rgb_[0] = r;
    rgb_[1] = g;
    rgb_[2] = b;
}

HAL_StatusTypeDef ws2812_show(void)
{
    uint16_t pos = 0u;
    uint32_t primask;
    HAL_StatusTypeDef st;

    if ((hspi_ == NULL) || (HAL_SPI_GetState(hspi_) != HAL_SPI_STATE_READY)) {
        return HAL_ERROR;
    }

    memset(frame_, 0x00, sizeof(frame_));

#if (WS2812_RGB_ORDER != 0)
    push_byte(&pos, scale(rgb_[0]));                /* RGB：先红 */
    push_byte(&pos, scale(rgb_[1]));
#else
    push_byte(&pos, scale(rgb_[1]));                /* GRB：先绿 */
    push_byte(&pos, scale(rgb_[0]));
#endif
    push_byte(&pos, scale(rgb_[2]));

    /* 整帧仅约 330us，关中断避免被打断导致错色 */
    primask = __get_PRIMASK();
    __disable_irq();
    st = HAL_SPI_Transmit(hspi_, frame_, (uint16_t)FRAME_BYTES, 10u);
    if (primask == 0u) {
        __enable_irq();
    }
    return st;
}

HAL_StatusTypeDef ws2812_set_color_and_show(uint8_t r, uint8_t g, uint8_t b)
{
    ws2812_set_color(r, g, b);
    return ws2812_show();
}

HAL_StatusTypeDef ws2812_off(void)
{
    ws2812_set_color(0u, 0u, 0u);
    return ws2812_show();
}


void RGB_ture()
{
    ws2812_set_brightness(100);
    ws2812_set_color_and_show(255,0,0);
}
void RGB_DISABLED()
{
    ws2812_set_brightness(100);
    ws2812_set_color_and_show(0,255,0);
}
void RGB_RUN()
{
    ws2812_set_brightness(100);
    ws2812_set_color_and_show(0,0,255);
}
void RGB_RC_LOST()
{
    if ((HAL_GetTick()/250u)&1u)
 {
    ws2812_set_brightness(100);
    ws2812_set_color_and_show(255,255,0);
 }else{ws2812_off();}

}
void RGB_FAULT()
{
    if ((HAL_GetTick()/250u)&1u)
    {
        ws2812_set_brightness(100);
        ws2812_set_color_and_show(255,0,0);
    }else{ws2812_off();}
}