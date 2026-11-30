#include "../Inc/bsp_can.h"
#include "fdcan.h"
#include "string.h"

static can_rx_callback_t g_can_rx_callback = NULL;

// 初始化：配置过滤器（接收所有ID）并启动中断
void BSP_CAN_Init(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    sFilterConfig.IdType       = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex  = 0;
    sFilterConfig.FilterType   = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1    = 0x0000;
    sFilterConfig.FilterID2    = 0x07FF;

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();//配置失败卡这里
    }

    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}

// 发送函数
HAL_StatusTypeDef BSP_CAN_Send(uint32_t id, uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef tx_header;

    if (len > CAN_MAX_DATA_LEN) return HAL_ERROR;

    tx_header.Identifier          = id;//报文
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    tx_header.DataLength          = len;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, data);
}

// 注册回调
void BSP_CAN_RegisterRxCallback(can_rx_callback_t callback) {
    g_can_rx_callback = callback;
}

// FDCAN 接收中断回调
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0)
    {
        FDCAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[CAN_MAX_DATA_LEN];
        can_frame_t frame;

        HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data);
        // 填充通用帧
        frame.id = rx_header.Identifier;
        frame.len = rx_header.DataLength;
        memcpy(frame.data, rx_data, frame.len);

        // 触发上层回调
        if (g_can_rx_callback != NULL) {
            g_can_rx_callback(&frame);
        }
    }
}