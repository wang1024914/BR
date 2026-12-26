#ifndef _DM4310_V12_H_
#define _DM4310_V12_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    DM4310_V12_OK = 0,
    DM4310_V12_ERR_PARAM,
    DM4310_V12_ERR_NOT_READY,
    DM4310_V12_ERR_OFFLINE,
    DM4310_V12_ERR_FAULT,
    DM4310_V12_ERR_CAN
} DM4310_V12_Result_e;

typedef struct
{
    bool online;
    bool parameters_ready;
    bool position_valid;
    bool output_position_valid;
    uint8_t error_code;
    uint32_t output_position_tick;
    float motor_position_rad;
    float output_position_rad;
    float p_max_rad;
    float v_max_rad_s;
    float t_max_nm;
    float torque_nm;
} DM4310_V12_Status_t;

/* 设备层：注册 CAN1 接收、读取 V1.2 参数并维护状态，不作遥控或限位决策。 */
void DM4310_V12_Init(void);
void DM4310_V12_Update(void);
int DM4310_V12_GetStatus(DM4310_V12_Status_t *out);

/* MIT 设备接口。限位和速度规划由 Control 层完成；传入值已按电机坐标系。 */
int DM4310_V12_SetMitCommand(float position_rad,
                             float velocity_rad_s,
                             float kp,
                             float kd,
                             float torque_ff_nm);
int DM4310_V12_Disable(void);

#endif
