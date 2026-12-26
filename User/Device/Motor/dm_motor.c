#include "dm_motor.h"

#include "Motor_config.h"

/*HAL_Delay只保留在DM驱动内部，用于满足连续写寄存器之间的时间间隔，不暴露到dm_motor.h*/
extern void HAL_Delay(uint32_t Delay);

uint8_t DM_Start_Cmd[8]       = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFCU}; //起始帧
uint8_t DM_Stop_Cmd[8]        = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFDU}; //停止帧
uint8_t DM_Save_Zone_Cmd[8]   = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFEU}; //保存参数帧
uint8_t DM_Clear_Error_Cmd[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFBU}; //清除错误帧

DM_Motor dm_motor;

/*--------------------------------------------------------------发送一帧DM电机数据--------------------------------------------------------------*/
static void DM_CAN_Send_Frame(BSP_CAN_Bus_e can_bus, uint32_t send_id, const uint8_t send_data[8])
{
    BSP_CAN_Frame_t motor_tx_message = {0};

    if (send_data == NULL)
    {
        return;
    }

    motor_tx_message.id     = send_id;
    motor_tx_message.length = 8U;
    memcpy(motor_tx_message.data, send_data, sizeof(motor_tx_message.data));

    /*BSP内部负责选择hfdcan句柄、检查发送FIFO并构造FDCAN发送头*/
    (void)BSP_CAN_Send(can_bus, &motor_tx_message);
}

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span   = x_max - x_min;
    float offset = x_min;

    if (x > x_max)
    {
        x = x_max;
    }
    else if (x < x_min)
    {
        x = x_min;
    }

    return (uint16_t)((x - offset) * ((float)((1UL << bits) - 1UL)) / span);
}

/*-----------------------------------------------------------达妙电机的不同控制模式---------------------------------------------------------*/
void CAN_Motor_DM_MIT(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des, float kp, float kd, float t_ff, float P_MIN, float P_MAX, float V_MIN, float V_MAX, float T_MIN, float T_MAX)
{
    uint8_t send_data_DM[8];

    uint16_t p_uint;
    uint16_t v_uint;
    uint16_t kp_uint;
    uint16_t kd_uint;
    uint16_t t_uint;

    p_uint  = float_to_uint(p_des, P_MIN, P_MAX, 16U);
    v_uint  = float_to_uint(v_des, V_MIN, V_MAX, 12U);
    kp_uint = float_to_uint(kp, 0.0f, 500.0f, 12U);
    kd_uint = float_to_uint(kd, 0.0f, 5.0f, 12U);
    t_uint  = float_to_uint(t_ff, T_MIN, T_MAX, 12U);

    send_data_DM[0] = (uint8_t)(p_uint >> 8);
    send_data_DM[1] = (uint8_t)p_uint;
    send_data_DM[2] = (uint8_t)(v_uint >> 4);
    send_data_DM[3] = (uint8_t)(((v_uint & 0x0FU) << 4) | (kp_uint >> 8));
    send_data_DM[4] = (uint8_t)kp_uint;
    send_data_DM[5] = (uint8_t)(kd_uint >> 4);
    send_data_DM[6] = (uint8_t)(((kd_uint & 0x0FU) << 4) | (t_uint >> 8));
    send_data_DM[7] = (uint8_t)t_uint;

    DM_CAN_Send_Frame(can_bus, ID, send_data_DM);
}

void CAN_Motor_DM_Pos_Speed(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des)
{
    const uint8_t *p_des_bytes = (const uint8_t *)&p_des;
    const uint8_t *v_des_bytes = (const uint8_t *)&v_des;
    uint8_t send_data_DM[8];

    send_data_DM[0] = p_des_bytes[0];
    send_data_DM[1] = p_des_bytes[1];
    send_data_DM[2] = p_des_bytes[2];
    send_data_DM[3] = p_des_bytes[3];
    send_data_DM[4] = v_des_bytes[0];
    send_data_DM[5] = v_des_bytes[1];
    send_data_DM[6] = v_des_bytes[2];
    send_data_DM[7] = v_des_bytes[3];

    DM_CAN_Send_Frame(can_bus, 0x100U + ID, send_data_DM);
}

void CAN_Motor_DM_Pos_Speed_Current(BSP_CAN_Bus_e can_bus, uint32_t ID, float p_des, float v_des, float i_des)
{
    const uint8_t *p_des_bytes = (const uint8_t *)&p_des;
    uint8_t send_data_DM[8];
    uint16_t v_uint;
    uint16_t i_uint;

    if (v_des < 0.0f)
    {
        v_des = 0.0f;
    }
    else if (v_des > 100.0f)
    {
        v_des = 100.0f;
    }

    if (i_des < 0.0f)
    {
        i_des = 0.0f;
    }
    else if (i_des > 1.0f)
    {
        i_des = 1.0f;
    }

    v_uint = (uint16_t)(v_des * 100.0f);
    i_uint = (uint16_t)(i_des * 10000.0f);

    send_data_DM[0] = p_des_bytes[0];
    send_data_DM[1] = p_des_bytes[1];
    send_data_DM[2] = p_des_bytes[2];
    send_data_DM[3] = p_des_bytes[3];
    send_data_DM[4] = (uint8_t)v_uint;
    send_data_DM[5] = (uint8_t)(v_uint >> 8);
    send_data_DM[6] = (uint8_t)i_uint;
    send_data_DM[7] = (uint8_t)(i_uint >> 8);

    DM_CAN_Send_Frame(can_bus, 0x300U + ID, send_data_DM);
}

/*----------------------------------------------------------操作达妙电机寄存器-------------------------------------------------------------*/
void CAN_Motor_DM_Write_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, uint32_t value)
{
    uint8_t send_data[8];

    send_data[0] = (uint8_t)(motor_id & 0xFFU);
    send_data[1] = (uint8_t)((motor_id >> 8) & 0xFFU);
    send_data[2] = 0x55U;
    send_data[3] = rid;
    send_data[4] = (uint8_t)(value & 0xFFU);
    send_data[5] = (uint8_t)((value >> 8) & 0xFFU);
    send_data[6] = (uint8_t)((value >> 16) & 0xFFU);
    send_data[7] = (uint8_t)((value >> 24) & 0xFFU);

    DM_CAN_Send_Frame(can_bus, 0x7FFU, send_data);
}

void CAN_Motor_DM_Save_Reg(BSP_CAN_Bus_e can_bus, uint32_t motor_id)
{
    uint8_t send_data[8] = {0};

    send_data[0] = (uint8_t)(motor_id & 0xFFU);
    send_data[1] = (uint8_t)((motor_id >> 8) & 0xFFU);
    send_data[2] = 0xAAU;

    DM_CAN_Send_Frame(can_bus, 0x7FFU, send_data);
}

void CAN_Motor_DM_Write_Reg_Float(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, float value)
{
    uint32_t value_u32;

    memcpy(&value_u32, &value, sizeof(float));
    CAN_Motor_DM_Write_Reg(can_bus, motor_id, rid, value_u32);
}

void CAN_Motor_DM_Write_Reg_Uint32(BSP_CAN_Bus_e can_bus, uint32_t motor_id, uint8_t rid, uint32_t value)
{
    CAN_Motor_DM_Write_Reg(can_bus, motor_id, rid, value);
}

/*-----------------------------------------------------达妙电机反馈帧解析-----------------------------------------------------*/
void CAN_Motor_DM_Feedback_Update(DM_Motor *motor_data, const uint8_t *rx_data)
{
    DM_Motor_msg *msg;
    uint8_t id;

    if ((motor_data == NULL) || (rx_data == NULL))
    {
        return;
    }

    id = rx_data[0] & 0x0FU;

    if (id == DM4310_ID)
    {
        msg = &motor_data->DM4310_ID4;
    }
    else if (id == DM4340p1_ID)
    {
        msg = &motor_data->DM4340p1_ID1;
    }
    else if (id == DM4340p2_ID)
    {
        msg = &motor_data->DM4340p2_ID3;
    }
    else if (id == DM10010L_ID)
    {
        msg = &motor_data->DM10010L_ID2;
    }
    else
    {
        return;
    }

    msg->ID       = id;
    msg->ERR      = (rx_data[0] >> 4) & 0x0FU;
    msg->position = (int16_t)(((uint16_t)rx_data[1] << 8) | rx_data[2]);
    msg->speed    = (int16_t)(((uint16_t)rx_data[3] << 4) | (rx_data[4] >> 4));
    msg->torque   = (uint16_t)(((uint16_t)(rx_data[4] & 0x0FU) << 8) | rx_data[5]);
    msg->T_Mos    = rx_data[6];
    msg->T_Rotor  = rx_data[7];
}

/*----------------------------------------------------------设置达妙电机各种参数-----------------------------------------------------------*/
void DM_Set_Mode(BSP_CAN_Bus_e can_bus, uint32_t id, uint8_t mode)
{
    if ((mode < DM_Mode_MIT) || (mode > DM_Mode_Pos_Speed_Current))
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Uint32(can_bus, id, DM_REG_CTRL_MODE, mode);
}

void DM_Set_AccDec(BSP_CAN_Bus_e can_bus, uint32_t id, float acc, float dec)
{
    if ((acc <= 0.0f) || (dec <= 0.0f))
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_ACC, acc);
    HAL_Delay(5U);
    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_DEC, -dec);
}

void DM_Set_MaxSpeed(BSP_CAN_Bus_e can_bus, uint32_t id, float max_speed)
{
    if (max_speed <= 0.0f)
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_MAX_SPD, max_speed);
}

void DM_Set_Timeout(BSP_CAN_Bus_e can_bus, uint32_t id, uint32_t timeout)
{
    CAN_Motor_DM_Write_Reg_Uint32(can_bus, id, DM_REG_TIMEOUT, timeout);
}

void DM_Set_CurrentLimit(BSP_CAN_Bus_e can_bus, uint32_t id, float oc_value)
{
    if ((oc_value <= 0.0f) || (oc_value >= 1.0f))
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_OC_VALUE, oc_value);
}

void DM_Set_TempLimit(BSP_CAN_Bus_e can_bus, uint32_t id, float temp_limit)
{
    if ((temp_limit < 80.0f) || (temp_limit >= 200.0f))
    {
        return;
    }

    CAN_Motor_DM_Write_Reg_Float(can_bus, id, DM_REG_OT_VALUE, temp_limit);
}

void DM_Save_Params(BSP_CAN_Bus_e can_bus, uint32_t id)
{
    CAN_Motor_DM_Save_Reg(can_bus, id);
}

/*-------------------------------------------------------------达妙电机发送命令帧------------------------------------------------------------*/
void CAN_Motor_DM_Commom_Cmd(BSP_CAN_Bus_e can_bus, uint32_t ID, const uint8_t *cmd)
{
    DM_CAN_Send_Frame(can_bus, ID, cmd);
}

void DM_Start(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
        case DM_Mode_MIT:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID, DM_Start_Cmd);
            break;

        case DM_Mode_Pos_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x100U, DM_Start_Cmd);
            break;

        case DM_Mode_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x200U, DM_Start_Cmd);
            break;

        case DM_Mode_Pos_Speed_Current:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x300U, DM_Start_Cmd);
            break;

        default:
            break;
    }
}

void DM_Stop(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
        case DM_Mode_MIT:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID, DM_Stop_Cmd);
            break;

        case DM_Mode_Pos_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x100U, DM_Stop_Cmd);
            break;

        case DM_Mode_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x200U, DM_Stop_Cmd);
            break;

        case DM_Mode_Pos_Speed_Current:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x300U, DM_Stop_Cmd);
            break;

        default:
            break;
    }
}

void DM_Save_Zone(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
        case DM_Mode_MIT:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID, DM_Save_Zone_Cmd);
            break;

        case DM_Mode_Pos_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x100U, DM_Save_Zone_Cmd);
            break;

        case DM_Mode_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x200U, DM_Save_Zone_Cmd);
            break;

        case DM_Mode_Pos_Speed_Current:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x300U, DM_Save_Zone_Cmd);
            break;

        default:
            break;
    }
}

void DM_Clear_Error(BSP_CAN_Bus_e can_bus, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
        case DM_Mode_MIT:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID, DM_Clear_Error_Cmd);
            break;

        case DM_Mode_Pos_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x100U, DM_Clear_Error_Cmd);
            break;

        case DM_Mode_Speed:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x200U, DM_Clear_Error_Cmd);
            break;

        case DM_Mode_Pos_Speed_Current:
            CAN_Motor_DM_Commom_Cmd(can_bus, ID + 0x300U, DM_Clear_Error_Cmd);
            break;

        default:
            break;
    }
}

/*---------------------------------------------------------------DM电机接收回调---------------------------------------------------------------*/
static void DM_Motor_CAN_RxCallback(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *receive_message)
{
    if ((receive_message == NULL) ||
        (receive_message->id != DMReturn_ID) ||
        (receive_message->length != 8U))
    {
        return;
    }

    /* CAN1 的 DM-J4310-2EC V1.2 由独立驱动解析，ID 3 不再误归类为旧表中的 4340P2。 */
    if ((can_bus == BSP_CAN_BUS_1) &&
        ((receive_message->data[0] & 0x0FU) == (DM4310_V12_ESC_ID & 0x0FU)))
    {
        return;
    }

    CAN_Motor_DM_Feedback_Update(&dm_motor, receive_message->data);
}

/*---------------------------------------------------------------DM电机初始化---------------------------------------------------------------*/
void DM_Motor_Init(void)
{
    /*三路CAN均可连接DM电机；BSP允许它与DJI等设备同时注册在同一路总线上*/
    (void)BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_1, DM_Motor_CAN_RxCallback);
    (void)BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_2, DM_Motor_CAN_RxCallback);
    (void)BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_3, DM_Motor_CAN_RxCallback);
}
