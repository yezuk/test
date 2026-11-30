/**
  ******************************************************************************
  * @file    ws2812_h723.h
  * @brief   WS2812 单灯珠驱动（STM32H723VGTx + SPI1）—— 精简版
  *
  *   固定配置，不提供其它选项：
  *     - 编码：3 个 SPI bit 拼 1 个 WS2812 bit（0 -> 100，1 -> 110）
  *     - SPI：3.125 MBits/s，即 SPI123CLK = 100MHz、Prescaler = 32
  *            此时 T0H = 0.32us、T1H = 0.64us、位周期 0.96us，全在规格内
  *     - 顺序：标准 GRB（灯珠是 RGB 序时把下面的宏改成 1）
  *     - 一帧 = 9 字节数据 + 120 字节复位（约 307us）
  *
  *   CubeMX 只需三项：Data Size = 8 Bits、First Bit = MSB First、
  *   CPOL = Low / CPHA = 1 Edge；Prescaler 配到 32（Baud Rate 显示 3.125 MBits/s）。
  *
  *   用法：
  *       ws2812_init(&hspi1);
  *       ws2812_set_brightness(64);              // 0~255
  *       ws2812_set_color_and_show(255, 0, 0);   // 亮红
  *       ws2812_off();                           // 熄灭
  ******************************************************************************
  */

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

/** @brief 绑定 SPI 句柄并发送一帧黑色（灯灭）。上电调用一次。 */
void ws2812_init(SPI_HandleTypeDef *hspi);

/** @brief 设置全局亮度 0~255（0 = 全黑，255 = 原始亮度），只影响后续发送。 */
void ws2812_set_brightness(uint8_t brightness);

/** @brief 设置颜色 0~255（只缓存，不发送）。 */
void ws2812_set_color(uint8_t r, uint8_t g, uint8_t b);

/** @brief 把缓存中的颜色通过 SPI 发送出去。 */
HAL_StatusTypeDef ws2812_show(void);

/** @brief 设置颜色并立即发送。 */
HAL_StatusTypeDef ws2812_set_color_and_show(uint8_t r, uint8_t g, uint8_t b);

/** @brief 熄灭（颜色清零并发送）。 */
HAL_StatusTypeDef ws2812_off(void);

#endif /* __WS2812_H723_H__ */
