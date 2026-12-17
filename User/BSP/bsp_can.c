#include "bsp_can.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

/*同一路CAN可能同时连接DJI、DM等设备，因此每路CAN保存多个上层接收回调*/
static BSP_CAN_RxCallback_t can_rx_callbacks[BSP_CAN_BUS_COUNT][BSP_CAN_RX_CALLBACK_MAX];

/*----------------------------------------------------------逻辑CAN编号映射HAL句柄----------------------------------------------------------*/
static FDCAN_HandleTypeDef *BSP_CAN_Get_Handle(BSP_CAN_Bus_e can_bus)
{
    if (can_bus == BSP_CAN_BUS_1)
    {
        return &hfdcan1;
    }
    else if (can_bus == BSP_CAN_BUS_2)
    {
        return &hfdcan2;
    }
    else if (can_bus == BSP_CAN_BUS_3)
    {
        return &hfdcan3;
    }

    return NULL;
}

/*---------------------------------------------------------------启动CAN总线---------------------------------------------------------------*/
BSP_CAN_Status_e BSP_CAN_Start(BSP_CAN_Bus_e can_bus)
{
    FDCAN_HandleTypeDef *hfdcan = BSP_CAN_Get_Handle(can_bus);

    if (hfdcan == NULL)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    /*未命中专用过滤器的标准帧进入FIFO0，扩展帧和远程帧直接丢弃*/
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return BSP_CAN_ERROR;
    }

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
        return BSP_CAN_ERROR;
    }

    return BSP_CAN_OK;
}

/*---------------------------------------------------------------发送CAN报文---------------------------------------------------------------*/
BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *send_message)
{
    FDCAN_HandleTypeDef *hfdcan;
    FDCAN_TxHeaderTypeDef can_tx_message = {0};

    if ((send_message == NULL) ||
        (send_message->id > BSP_CAN_STANDARD_ID_MAX) ||
        (send_message->length > 8U))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    hfdcan = BSP_CAN_Get_Handle(can_bus);

    if (hfdcan == NULL)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
    {
        return BSP_CAN_BUSY;
    }

    can_tx_message.Identifier          = send_message->id;
    can_tx_message.IdType              = FDCAN_STANDARD_ID;
    can_tx_message.TxFrameType         = FDCAN_DATA_FRAME;
    // 经典帧长度0~8与DLC枚举值相同，直接赋值
    can_tx_message.DataLength          = (uint32_t)send_message->length;
    can_tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    can_tx_message.BitRateSwitch       = FDCAN_BRS_OFF;
    can_tx_message.FDFormat            = FDCAN_CLASSIC_CAN;
    can_tx_message.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    can_tx_message.MessageMarker       = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &can_tx_message, send_message->data) != HAL_OK)
    {
        return BSP_CAN_ERROR;
    }

    return BSP_CAN_OK;
}

/*-------------------------------------------------------------注册CAN接收回调-------------------------------------------------------------*/
BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e can_bus, BSP_CAN_RxCallback_t rx_callback)
{
    uint8_t callback_index;

    if (can_bus >= BSP_CAN_BUS_COUNT)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    /*传入NULL时清空当前总线的全部接收回调，主要用于重新初始化*/
    if (rx_callback == NULL)
    {
        memset(can_rx_callbacks[can_bus], 0, sizeof(can_rx_callbacks[can_bus]));
        return BSP_CAN_OK;
    }

    /*重复注册同一个回调时直接返回成功，避免重复解析同一帧报文*/
    for (callback_index = 0U; callback_index < BSP_CAN_RX_CALLBACK_MAX; callback_index++)
    {
        if (can_rx_callbacks[can_bus][callback_index] == rx_callback)
        {
            return BSP_CAN_OK;
        }
    }

    /*找到空闲位置后追加回调，不覆盖已经注册的其他设备回调*/
    for (callback_index = 0U; callback_index < BSP_CAN_RX_CALLBACK_MAX; callback_index++)
    {
        if (can_rx_callbacks[can_bus][callback_index] == NULL)
        {
            can_rx_callbacks[can_bus][callback_index] = rx_callback;
            return BSP_CAN_OK;
        }
    }

    return BSP_CAN_BUSY;
}

/*----------------------------------------------------轮询接收FIFO0并把每帧分发给上层回调----------------------------------------------------*/
void BSP_CAN_Poll(BSP_CAN_Bus_e can_bus)
{
    FDCAN_HandleTypeDef *hfdcan = BSP_CAN_Get_Handle(can_bus);
    FDCAN_RxHeaderTypeDef can_rx_header;
    BSP_CAN_Frame_t receive_message;
    uint8_t callback_index;

    if (hfdcan == NULL)
    {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &can_rx_header, receive_message.data) != HAL_OK)
        {
            return;
        }

        if ((can_rx_header.IdType != FDCAN_STANDARD_ID) ||
            (can_rx_header.RxFrameType != FDCAN_DATA_FRAME))
        {
            continue;
        }

        receive_message.id = can_rx_header.Identifier;
        receive_message.length = (uint8_t)can_rx_header.DataLength;

        for (callback_index = 0U; callback_index < BSP_CAN_RX_CALLBACK_MAX; callback_index++)
        {
            if (can_rx_callbacks[can_bus][callback_index] != NULL)
            {
                can_rx_callbacks[can_bus][callback_index](can_bus, &receive_message);
            }
        }
    }
}
