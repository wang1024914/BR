#include "bsp_can.h"
/*同一路CAN可能同时连接DJI、DM等设备，因此每路CAN保存多个上层接收回调*/
static BSP_CAN_RxCallback_t can_rx_callbacks[BSP_CAN_BUS_COUNT][BSP_CAN_RX_CALLBACK_MAX];
static BSP_CAN_RxCallback_t ext_rx[BSP_CAN_BUS_COUNT];

BSP_CAN_Status_e BSP_CAN_RegisterExtRxCallback(BSP_CAN_Bus_e can_bus, BSP_CAN_RxCallback_t callback)
{
    if ((unsigned)can_bus >= BSP_CAN_BUS_COUNT || callback == NULL)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if (ext_rx[can_bus] != NULL && ext_rx[can_bus] != callback)
    {
        return BSP_CAN_BUSY;
    }
    ext_rx[can_bus] = callback;
    return BSP_CAN_OK;
}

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

/*------------------------------------------------------------数据长度转换为DLC------------------------------------------------------------*/
static uint32_t BSP_CAN_Length_To_DLC(uint8_t length)
{
    if (length == 0U)
    {
        return FDCAN_DLC_BYTES_0;
    }
    else if (length == 1U)
    {
        return FDCAN_DLC_BYTES_1;
    }
    else if (length == 2U)
    {
        return FDCAN_DLC_BYTES_2;
    }
    else if (length == 3U)
    {
        return FDCAN_DLC_BYTES_3;
    }
    else if (length == 4U)
    {
        return FDCAN_DLC_BYTES_4;
    }
    else if (length == 5U)
    {
        return FDCAN_DLC_BYTES_5;
    }
    else if (length == 6U)
    {
        return FDCAN_DLC_BYTES_6;
    }
    else if (length == 7U)
    {
        return FDCAN_DLC_BYTES_7;
    }
    else if (length == 8U)
    {
        return FDCAN_DLC_BYTES_8;
    }

    return FDCAN_DLC_BYTES_0;
}

/*------------------------------------------------------------DLC转换为数据长度------------------------------------------------------------*/
static uint8_t BSP_CAN_DLC_To_Length(uint32_t dlc)
{
    if (dlc == FDCAN_DLC_BYTES_0)
    {
        return 0U;
    }
    else if (dlc == FDCAN_DLC_BYTES_1)
    {
        return 1U;
    }
    else if (dlc == FDCAN_DLC_BYTES_2)
    {
        return 2U;
    }
    else if (dlc == FDCAN_DLC_BYTES_3)
    {
        return 3U;
    }
    else if (dlc == FDCAN_DLC_BYTES_4)
    {
        return 4U;
    }
    else if (dlc == FDCAN_DLC_BYTES_5)
    {
        return 5U;
    }
    else if (dlc == FDCAN_DLC_BYTES_6)
    {
        return 6U;
    }
    else if (dlc == FDCAN_DLC_BYTES_7)
    {
        return 7U;
    }
    else if (dlc == FDCAN_DLC_BYTES_8)
    {
        return 8U;
    }

    return 0U;
}

/*---------------------------------------------------------------启动CAN总线---------------------------------------------------------------*/
BSP_CAN_Status_e BSP_CAN_Start(BSP_CAN_Bus_e can_bus)
{
    FDCAN_HandleTypeDef *hfdcan = BSP_CAN_Get_Handle(can_bus);

    if (hfdcan == NULL)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    /*未命中专用过滤器的标准帧进入FIFO0，按回调注册情况接收扩展帧，拒收远程帧*/
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     ext_rx[can_bus] ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return BSP_CAN_ERROR;
    }

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
        return BSP_CAN_ERROR;
    }

    /*使能FIFO0新报文中断，收到报文后进入HAL_FDCAN_RxFifo0Callback*/
    if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
    {
        return BSP_CAN_ERROR;
    }

    return BSP_CAN_OK;
}

/*---------------------------------------------------------------发送CAN报文---------------------------------------------------------------*/
static BSP_CAN_Status_e SendFrame(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *send_message, uint32_t id_type)
{
    FDCAN_HandleTypeDef *hfdcan;
    FDCAN_TxHeaderTypeDef can_tx_message = {0};

    if ((send_message == NULL) ||
        (send_message->id > (id_type == FDCAN_STANDARD_ID ? BSP_CAN_STANDARD_ID_MAX : 0x1FFFFFFFU)) ||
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
    can_tx_message.IdType              = id_type;
    can_tx_message.TxFrameType         = FDCAN_DATA_FRAME;
    can_tx_message.DataLength          = BSP_CAN_Length_To_DLC(send_message->length);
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

BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *message)
{
    return SendFrame(can_bus, message, FDCAN_STANDARD_ID);
}

BSP_CAN_Status_e BSP_CAN_SendExt(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *message)
{
    return SendFrame(can_bus, message, FDCAN_EXTENDED_ID);
}

/*-------------------------------------------------------------注册CAN接收回调-------------------------------------------------------------*/
BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e can_bus, BSP_CAN_RxCallback_t rx_callback)
{
    uint8_t callback_index;

    if (can_bus >= BSP_CAN_BUS_COUNT)
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    /*传入NULL时清空当前总线的全部接收回调，主要用于重新初始化或主机测试*/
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

/*---------------------------------------------------------------CAN接收中断---------------------------------------------------------------*/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef can_rx_message;
    BSP_CAN_Frame_t receive_message;
    BSP_CAN_Bus_e can_bus;
    uint8_t callback_index;

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    {
        return;
    }

    /*根据HAL回调传入的句柄判断报文来自哪一路逻辑CAN*/
    if (hfdcan == &hfdcan1)
    {
        can_bus = BSP_CAN_BUS_1;
    }
    else if (hfdcan == &hfdcan2)
    {
        can_bus = BSP_CAN_BUS_2;
    }
    else if (hfdcan == &hfdcan3)
    {
        can_bus = BSP_CAN_BUS_3;
    }
    else
    {
        return;
    }

    /*一次中断可能积累多条报文，循环读取直到FIFO0为空*/
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        memset(&receive_message, 0, sizeof(receive_message));

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &can_rx_message, receive_message.data) != HAL_OK)
        {
            break;
        }

        receive_message.id     = can_rx_message.Identifier;
        receive_message.length = BSP_CAN_DLC_To_Length(can_rx_message.DataLength);

        if (can_rx_message.IdType == FDCAN_EXTENDED_ID)
        {
            if (ext_rx[can_bus] != NULL)
            {
                ext_rx[can_bus](can_bus, &receive_message);
            }
            continue;
        }

        /*依次通知当前CAN总线上注册的设备驱动，由各驱动根据报文ID决定是否解析*/
        for (callback_index = 0U; callback_index < BSP_CAN_RX_CALLBACK_MAX; callback_index++)
        {
            if (can_rx_callbacks[can_bus][callback_index] != NULL)
            {
                can_rx_callbacks[can_bus][callback_index](can_bus, &receive_message);
            }
        }
    }
}
