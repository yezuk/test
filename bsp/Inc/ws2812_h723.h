

#ifndef __WS2812_H723_H__
#define __WS2812_H723_H__

#include "main.h"
#include <stdint.h>

/**
 * @brief 灯珠字节顺序。
 *        0 = GRB，标准 WS2812 / WS2812B；
 *        1 = RGB，部分兼容片、5mm 直插模块（症状：要红却亮绿）。
 */
#ifndef WS2812_RGB_ORDER
#define WS2812_RGB_ORDER    0
#endif


void ws2812_init(SPI_HandleTypeDef *hspi);
//亮度
void ws2812_set_brightness(uint8_t brightness);
//设置颜色不发送
void ws2812_set_color(uint8_t r, uint8_t g, uint8_t b);
HAL_StatusTypeDef ws2812_show(void);

HAL_StatusTypeDef ws2812_set_color_and_show(uint8_t r, uint8_t g, uint8_t b);
//关闭
HAL_StatusTypeDef ws2812_off(void);

void RGB_ture();
void RGB_DISABLED();
void RGB_RUN();
void RGB_RC_LOST();
void RGB_FAULT();
#endif /* __WS2812_H723_H__ */
