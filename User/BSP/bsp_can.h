#ifndef _BSP_CAN_H
#define _BSP_CAN_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "fdcan.h"

#define BSP_CAN_STANDARD_ID_MAX         0x7FFU                  //标准帧最大标识符
#define BSP_CAN_RX_CALLBACK_MAX         6U                      //每路CAN最多允许注册的上层接收回调数量

/*---------------------------------------------------------------CAN总线编号---------------------------------------------------------------*/
typedef enum
{
    BSP_CAN_BUS_1 = 0U,                //逻辑CAN1，对应hfdcan1
    BSP_CAN_BUS_2,                     //逻辑CAN2，对应hfdcan2
    BSP_CAN_BUS_3,                     //逻辑CAN3，对应hfdcan3
    BSP_CAN_BUS_COUNT                  //CAN总线数量，用于数组长度和参数检查
} BSP_CAN_Bus_e;

/*---------------------------------------------------------------CAN操作状态---------------------------------------------------------------*/
typedef enum
{
    BSP_CAN_OK = 0U,                   //操作成功
    BSP_CAN_BUSY,                      //发送FIFO已满，当前无法发送
    BSP_CAN_ERROR,                     //HAL操作失败
    BSP_CAN_INVALID_ARGUMENT           //总线、ID、长度或指针参数无效
} BSP_CAN_Status_e;

/*---------------------------------------------------------------通用CAN报文---------------------------------------------------------------*/
typedef struct
{
    uint32_t id;                       //标准帧 11 位或扩展帧 29 位，由收发接口区分
    uint8_t length;                    //有效数据长度，范围0~8字节
    uint8_t data[8];                   //CAN报文数据
} BSP_CAN_Frame_t;

/*BSP接收回调，上层根据can_bus和报文ID选择对应设备进行解析*/
typedef void (*BSP_CAN_RxCallback_t)(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *receive_message);

/*---------------------------------------------------------------BSP CAN接口---------------------------------------------------------------*/
BSP_CAN_Status_e BSP_CAN_Start(BSP_CAN_Bus_e can_bus);
BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *send_message);
BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e can_bus, BSP_CAN_RxCallback_t rx_callback);

/* 每路总线在 Start 前注册一个扩展帧回调，未注册的总线仍拒收扩展帧。 */
BSP_CAN_Status_e BSP_CAN_RegisterExtRxCallback(BSP_CAN_Bus_e can_bus, BSP_CAN_RxCallback_t callback);
BSP_CAN_Status_e BSP_CAN_SendExt(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *message);

#endif
