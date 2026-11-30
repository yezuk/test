//
// Created by shengye on 2026/11/30.
//

#ifndef INC_32H723_BSP_CAN_H
#define INC_32H723_BSP_CAN_H

#include "stm32h7xx_hal.h" // 根据你的芯片型号调整

// 定义最大数据长度
#define CAN_MAX_DATA_LEN 8

// CAN报文结构体
typedef struct {
    uint32_t id;                    // 报文ID
    uint8_t  data[CAN_MAX_DATA_LEN];// 数据载荷
    uint8_t  len;                   // 数据长度
} can_frame_t;

void BSP_CAN_Init(void);

// 通用发送函数
HAL_StatusTypeDef BSP_CAN_Send(uint32_t id, uint8_t *data, uint8_t len);

// 注册接收回调函数(定义一个函数，必须是can_frame_t *frame为参数
typedef void (*can_rx_callback_t)(can_frame_t *frame);
void BSP_CAN_RegisterRxCallback(can_rx_callback_t callback);
#endif //INC_32H723_BSP_CAN_H
