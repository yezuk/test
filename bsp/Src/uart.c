#include "main.h"
#include "uart.h"
#include "command.h"
#include "tim.h"
#include "usart.h"

typedef UART_HandleTypeDef bsp_uart_handle_t;

static bsp_uart_handle_t *handle[BSP_UART_DEVICE_COUNT] ={

 [E_UART_10] = &huart10

};

/* DMA 落地缓冲：与指令环形队列 buffer 分开，DMA 只写这里，
   回调再拷入队列，避免 DMA 覆盖未解析数据。放 SRAM4（DMA1 可达，DTCM 不可达） */
#define UART_DMA_RX_SIZE 64u
__attribute__((section(".sram4_dma"), aligned(32)))
static uint8_t dma_rx_buf[UART_DMA_RX_SIZE];

/**
 * @brief  初始化对应串口 DMA 接收
 */
void bsp_uart_rx_init(bsp_uart_e device)
{
 if (device >= BSP_UART_DEVICE_COUNT || handle[device] == NULL) return;
 HAL_UARTEx_ReceiveToIdle_DMA(handle[device], dma_rx_buf, UART_DMA_RX_SIZE);

 // 可选：关闭 DMA 半传输中断，避免触发多余的回调
 __HAL_DMA_DISABLE_IT(handle[device]->hdmarx, DMA_IT_HT);
}

 void bsp_uart_send(bsp_uart_e device, const uint8_t *data, const uint32_t len)
{
 HAL_UART_Transmit(handle[device], data, len, HAL_MAX_DELAY);
}



 void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
 {
 /* UART5(DBUS) 的接收事件交给遥控器驱动处理 */
 if (huart == &huart5) {
  dr16_rx_event(huart, Size);
  return;
 }
 //代码。。。。。。。。
 bsp_uart_e device;
 for (device = 0; device < BSP_UART_DEVICE_COUNT; device++) {
  if (handle[device] == huart) break;
 }
 if (device >= BSP_UART_DEVICE_COUNT) return;

   /* 若 DCache 开启，先失效落地缓冲对应缓存行，确保读到 DMA 写入的新字节；
      DCache 未开启时该操作无副作用 */
   SCB_InvalidateDCache_by_Addr((uint32_t *)dma_rx_buf, (int32_t)UART_DMA_RX_SIZE);

   /* 把本次收到的字节写入指令环形队列（内部推进 writeIndex），
      上层用 Command_GetCommand() 解析完整指令 */
   if (Size > 0u && Size <= UART_DMA_RX_SIZE) {
       Command_Write(dma_rx_buf, (uint8_t)Size);
   }

   /* NORMAL 模式 DMA 收完即停，重新挂接收 */
   HAL_UARTEx_ReceiveToIdle_DMA(huart, dma_rx_buf, UART_DMA_RX_SIZE);
   __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
 };

