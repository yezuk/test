#include "vofa.h"

/* DMA1 不能访问 DTCM，发送缓冲必须放在 SRAM4 */
 #define VOFA_TX_BUF_SIZE  100u

 __attribute__((section(".sram4_dma"), aligned(32)))
 static uint8_t firewater_tx_buf[VOFA_TX_BUF_SIZE];

 __attribute__((section(".sram4_dma"), aligned(32)))
 static uint8_t justfloat_tx_buf[VOFA_TX_BUF_SIZE];

// 按printf格式写，最后必须加\r\n
void Vofa_FireWater(const char *format, ...)
{
    uint32_t n;
    va_list args;

    va_start(args, format);
    n = vsnprintf((char *)firewater_tx_buf, VOFA_TX_BUF_SIZE, format, args);
    va_end(args);

    if (n >= VOFA_TX_BUF_SIZE) {
        n = VOFA_TX_BUF_SIZE - 1u;
    }

    //....在此替换你的串口发送函数...........
    HAL_UART_Transmit_DMA(&huart10, firewater_tx_buf, (uint16_t)n);
    //......................................
}

// 输入个数和数组地址
void Vofa_JustFloat(float *_data, uint8_t _num)
{
    uint8_t temp_end[4] = {0, 0, 0x80, 0x7F};

    /* 24 个 float + 4 字节帧尾 = 100 字节 */
    if (_num > 24u) {
        return;
    }

    memcpy(justfloat_tx_buf, _data, sizeof(float) * _num);
    memcpy(&justfloat_tx_buf[_num * 4u], temp_end, 4u);

    //....在此替换你的串口发送函数...........
    HAL_UART_Transmit_DMA(&huart10, justfloat_tx_buf, (uint16_t)((_num + 1u) * 4u));
    //......................................
}

/*...........示例..............
    float f1=0.5,f2=114.514;
    Vofa_FireWater("%f,%f\r\n", f1, f2);

    float f3[3]={88.77,0.66,55.44};
    Vofa_JustFloat(f3, 3);
*/
