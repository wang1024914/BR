#ifndef _DM_MOTOR_H
#define _DM_MOTOR_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "bsp_can.h"

#define DMReturn_ID                  0x00U     //DM电机返回标识符，通过反馈帧中的电机ID判断是哪一个电机

#define DM4340p1_ID                  0x01U     //自定义电机ID，与上位机设置一致
#define DM10010L_ID                  0x02U
#define DM4340p2_ID                  0x03U
#define DM4310_ID                    0x04U

#define DM_Mode_MIT                  1U        //MIT模式，位置速度电流环
#define DM_Mode_Pos_Speed            2U        //位置速度模式
#define DM_Mode_Speed                3U        //速度模式
#define DM_Mode_Pos_Speed_Current    4U        //位置速度电流模式

#define DM_REG_OT_VALUE              2U        //过温保护值
#define DM_REG_OC_VALUE              3U        //过流保护值
#define DM_REG_ACC                   4U        //加速度
#define DM_REG_DEC                   5U        //减速度
#define DM_REG_MAX_SPD               6U        //最大速度
#define DM_REG_TIMEOUT               9U        //超时时间
#define DM_REG_CTRL_MODE             10U       //控制模式

/*---------------------------------------------------------------DM电机反馈数据---------------------------------------------------------------*/
typedef struct
{
    int16_t position;
    int16_t speed;
    uint16_t torque;
    uint8_t T_Mos;
    uint8_t T_Rotor;
    uint8_t ID;
    uint8_t ERR;
} DM_Motor_msg;

typedef struct
{
    DM_Motor_msg DM4340p1_ID1;
    DM_Motor_msg DM10010L_ID2;
    DM_Motor_msg DM4340p2_ID3;
    DM_Motor_msg DM4310_ID4;
} DM_Motor;

extern DM_Motor dm_motor;

/*---------------------------------------------------------------DM电机接口---------------------------------------------------------------*/
void DM_Motor_Init(void);

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);
void CAN_Motor_DM_MIT(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des, float kp, float kd, float t_ff, float P_MIN, float P_MAX, float V_MIN, float V_MAX, float T_MIN, float T_MAX);
void CAN_Motor_DM_Pos_Speed(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des);
void CAN_Motor_DM_Pos_Speed_Current(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des, float i_des);

void CAN_Motor_DM_Write_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, uint32_t value);
void CAN_Motor_DM_Save_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id);
void CAN_Motor_DM_Write_Reg_Float(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, float value);
void CAN_Motor_DM_Write_Reg_Uint32(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, uint32_t value);
void CAN_Motor_DM_Feedback_Update(DM_Motor *motor_data, const uint8_t *rx_data);

void DM_Set_Mode(BSP_CAN_Bus_e can_bus, uint32_t id, uint8_t mode);
void DM_Set_AccDec(BSP_CAN_Bus_e can_bus, uint32_t id, float acc, float dec);
void DM_Set_MaxSpeed(BSP_CAN_Bus_e can_bus, uint32_t id, float max_speed);
void DM_Set_Timeout(BSP_CAN_Bus_e can_bus, uint32_t id, uint32_t timeout);
void DM_Set_CurrentLimit(BSP_CAN_Bus_e can_bus, uint32_t id, float oc_value);
void DM_Set_TempLimit(BSP_CAN_Bus_e can_bus, uint32_t id, float temp_limit);
void DM_Save_Params(BSP_CAN_Bus_e can_bus, uint32_t id);

void CAN_Motor_DM_Commom_Cmd(BSP_CAN_Bus_e can_bus, uint32_t ID, const uint8_t *cmd);
void DM_Start(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID);
void DM_Stop(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID);
void DM_Save_Zone(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID);
void DM_Clear_Error(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID);

#endif
