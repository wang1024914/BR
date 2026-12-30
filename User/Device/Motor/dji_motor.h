#ifndef _DJI_MOTOR_H
#define _DJI_MOTOR_H

#include <stdint.h>
#include <stddef.h>
#include "bsp_can.h"
#include "pid.h"
#include "Motor_config.h"

typedef enum
{
    DJI_MOTOR_M3508 = 0U,
    DJI_MOTOR_GM6020
} DJI_Motor_Type_e;

typedef enum
{
    SPEED_CONTROL = 0U,
    ANGLE_CONTROL,
    ZERO_CURRENT
} DJI_Control_Mode_e;

/*---------------------------------------------------------------DJI电机统一结构体---------------------------------------------------------------*/
typedef struct
{
    DJI_Motor_Type_e motor_type;        //电机型号
    uint8_t motor_id;                   //电机逻辑ID

    uint16_t ecd;                       //当前机械角度，范围0~8191
    uint16_t last_ecd;                  //上一次机械角度
    int32_t total_ecd;                  //累计机械角度
    volatile int16_t speed;             //反馈转速
    int16_t current;                    //反馈电流或转矩电流
    uint8_t temperature;                //电机温度
    volatile uint32_t last_rx_ms;      // 最近一次有效反馈的 HAL 时间戳，ms
    volatile uint8_t first_receive;     //首次接收标志

    int16_t target_speed;               //目标转速
    int32_t target_ecd;                 //目标累计角度
    int16_t current_out;                //最终发送输出

    PID_t *speed_pid;                   //对应电机的速度环PID
    PID_t *angle_pid;                   //对应电机的位置环PID
} DJI_Motor_t;

typedef struct
{
    DJI_Motor_t ID1;
    DJI_Motor_t ID2;
    DJI_Motor_t ID3;
    DJI_Motor_t ID4;
    DJI_Motor_t ID5;
    DJI_Motor_t ID6;
    DJI_Motor_t ID7;
    DJI_Motor_t ID8;
} M3508;

typedef struct
{
    DJI_Motor_t ID1;
    DJI_Motor_t ID2;
    DJI_Motor_t ID3;
    DJI_Motor_t ID4;
    DJI_Motor_t ID5;
    DJI_Motor_t ID6;
    DJI_Motor_t ID7;
} M6020;

extern M3508 motor_3508;
extern M6020 motor_6020;

/*---------------------------------------------------------------DJI电机接口---------------------------------------------------------------*/
void DJI_Motor_Init(void);

void CAN1_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode);
void CAN2_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode);
void CAN3_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode);

DJI_Motor_t *DJI_Motor_Get_M3508(uint8_t motor_id);

/* 一次控制多台电机，同一发送标识符只发一帧；count 不超过 4 */
void DJI_Motor_Send_Group(BSP_CAN_Bus_e can_bus, DJI_Motor_t *const motors[], uint8_t count, DJI_Control_Mode_e control_mode);

#endif
