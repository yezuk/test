

#ifndef INC_32H723_UART_H
#define INC_32H723_UART_H

#define BSP_UART_DEVICE_COUNT 6

//增加串口直接在这添，后面代码改参数就可以
typedef enum {
    E_UART_10


} bsp_uart_e;
void bsp_uart_rx_init(bsp_uart_e device);
void bsp_uart_send(bsp_uart_e device, const uint8_t *data, const uint32_t len);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void dr16_rx_event(UART_HandleTypeDef *huart, uint16_t Size); /* dr16.c：UART5(DBUS) 接收事件处理 */
#endif //INC_32H723_UART_H
