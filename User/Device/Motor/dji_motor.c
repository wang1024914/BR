#include "dji_motor.h"

#define DJI_SEND_ID_200                 0x200U                  //M2006、M3508的ID1~4发送标识符
#define DJI_SEND_ID_1FF                 0x1FFU                  //M2006、M3508的ID5~8和GM6020的ID1~4发送标识符
#define DJI_SEND_ID_2FF                 0x2FFU                  //GM6020的ID5~7发送标识符
#define DJI_FEEDBACK_ID_MIN             0x201U                  //最小反馈标识符
#define DJI_FEEDBACK_ID_MAX             0x20BU                  //最大反馈标识符

#define DJI_MOTOR_INIT(type, id, speed, angle)    \
    {                                             \
        .motor_type = (type),                     \
        .motor_id   = (id),                       \
        .speed_pid  = &(speed),                   \
        .angle_pid  = &(angle),                   \
    }

/*---------------------------------------------------------------定义三种电机对象---------------------------------------------------------------*/
M2006 motor_2006 =
{
    .ID1 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 1U, motor_2006_speed.ID1, motor_2006_angle.ID1),
    .ID2 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 2U, motor_2006_speed.ID2, motor_2006_angle.ID2),
    .ID3 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 3U, motor_2006_speed.ID3, motor_2006_angle.ID3),
    .ID4 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 4U, motor_2006_speed.ID4, motor_2006_angle.ID4),
    .ID5 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 5U, motor_2006_speed.ID5, motor_2006_angle.ID5),
    .ID6 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 6U, motor_2006_speed.ID6, motor_2006_angle.ID6),
    .ID7 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 7U, motor_2006_speed.ID7, motor_2006_angle.ID7),
    .ID8 = DJI_MOTOR_INIT(DJI_MOTOR_M2006, 8U, motor_2006_speed.ID8, motor_2006_angle.ID8),
};

M3508 motor_3508 =
{
    .ID1 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 1U, motor_3508_speed.ID1, motor_3508_angle.ID1),
    .ID2 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 2U, motor_3508_speed.ID2, motor_3508_angle.ID2),
    .ID3 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 3U, motor_3508_speed.ID3, motor_3508_angle.ID3),
    .ID4 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 4U, motor_3508_speed.ID4, motor_3508_angle.ID4),
    .ID5 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 5U, motor_3508_speed.ID5, motor_3508_angle.ID5),
    .ID6 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 6U, motor_3508_speed.ID6, motor_3508_angle.ID6),
    .ID7 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 7U, motor_3508_speed.ID7, motor_3508_angle.ID7),
    .ID8 = DJI_MOTOR_INIT(DJI_MOTOR_M3508, 8U, motor_3508_speed.ID8, motor_3508_angle.ID8),
};

M6020 motor_6020 =
{
    .ID1 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 1U, motor_6020_speed.ID1, motor_6020_angle.ID1),
    .ID2 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 2U, motor_6020_speed.ID2, motor_6020_angle.ID2),
    .ID3 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 3U, motor_6020_speed.ID3, motor_6020_angle.ID3),
    .ID4 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 4U, motor_6020_speed.ID4, motor_6020_angle.ID4),
    .ID5 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 5U, motor_6020_speed.ID5, motor_6020_angle.ID5),
    .ID6 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 6U, motor_6020_speed.ID6, motor_6020_angle.ID6),
    .ID7 = DJI_MOTOR_INIT(DJI_MOTOR_GM6020, 7U, motor_6020_speed.ID7, motor_6020_angle.ID7),
};

typedef struct
{
    uint32_t feedback_id;               //电机反馈标识符
    uint32_t send_id;                   //电机发送标识符
    uint8_t send_slot;                  //电机在8字节报文中的位置
    float output_max;                   //对应电机输出范围
} DJI_Motor_Protocol_t;

typedef struct
{
    int16_t send_200[4];                                                        //CAN1/CAN2/CAN3发送缓存，2006和3508ID1~4电机对应的输出
    int16_t send_1ff[4];                                                        //CAN1/CAN2/CAN3发送缓存，2006和3508ID5~8电机以及6020ID1~4电机对应的输出
    int16_t send_2ff[4];                                                        //CAN1/CAN2/CAN3发送缓存，6020ID5~7电机对应的输出
    DJI_Motor_t *feedback_map[DJI_FEEDBACK_ID_MAX - DJI_FEEDBACK_ID_MIN + 1U];  //CAN1/CAN2/CAN3反馈映射表，索引为反馈ID减去最小反馈ID
} DJI_CAN_Data_t;

static DJI_CAN_Data_t can1_motor_data;                          //CAN1发送缓存和反馈映射
static DJI_CAN_Data_t can2_motor_data;                          //CAN2发送缓存和反馈映射
static DJI_CAN_Data_t can3_motor_data;                          //CAN3发送缓存和反馈映射

/*-----------------------------------------------------根据电机型号和ID选择CAN报文参数-----------------------------------------------------*/
static void DJI_Motor_Get_Protocol(const DJI_Motor_t *motor, DJI_Motor_Protocol_t *protocol)
{
    if ((motor->motor_type == DJI_MOTOR_M2006) || (motor->motor_type == DJI_MOTOR_M3508))
    {
        protocol->feedback_id = 0x200U + motor->motor_id;

        if (motor->motor_id <= 4U)
        {
            protocol->send_id   = DJI_SEND_ID_200;
            protocol->send_slot = motor->motor_id - 1U;
        }
        else
        {
            protocol->send_id   = DJI_SEND_ID_1FF;
            protocol->send_slot = motor->motor_id - 5U;
        }

        protocol->output_max = (motor->motor_type == DJI_MOTOR_M2006) ? M2006_OUTPUT_MAX : M3508_OUTPUT_MAX;
    }
    else
    {
        protocol->feedback_id = 0x204U + motor->motor_id;

        if (motor->motor_id <= 4U)
        {
            protocol->send_id   = DJI_SEND_ID_1FF;
            protocol->send_slot = motor->motor_id - 1U;
        }
        else
        {
            protocol->send_id   = DJI_SEND_ID_2FF;
            protocol->send_slot = motor->motor_id - 5U;
        }

        protocol->output_max = GM6020_OUTPUT_MAX;
    }
}

/*--------------------------------------------------------计算速度环或位置速度串级环----------------------------------------------------------*/
static int16_t DJI_Motor_Control_Calc(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode, float output_max)
{
    float output;

    if (control_mode == ANGLE_CONTROL)
    {
        float speed_set = PID_Calc(motor->angle_pid, (float)motor->target_ecd, (float)motor->total_ecd);

        output = PID_Calc(motor->speed_pid, speed_set, (float)motor->speed);
    }
    else if (control_mode == SPEED_CONTROL)
    {
        output = PID_Calc(motor->speed_pid, (float)motor->target_speed, (float)motor->speed);
    }

    if (output > output_max)
    {
        output = output_max;
    }
    else if (output < -output_max)
    {
        output = -output_max;
    }

    motor->current_out = (int16_t)output;

    return motor->current_out;
}

/*--------------------------------------------------------------发送一组电机数据--------------------------------------------------------------*/
static void DJI_CAN_Send_Frame(BSP_CAN_Bus_e can_bus, uint32_t send_id, const int16_t output[4])
{
    BSP_CAN_Frame_t motor_tx_message = {0};

    motor_tx_message.id     = send_id;
    motor_tx_message.length = 8U;

    for (uint8_t slot = 0U; slot < 4U; slot++)
    {
        uint16_t value = (uint16_t)output[slot];

        motor_tx_message.data[slot * 2U]      = (uint8_t)(value >> 8);
        motor_tx_message.data[slot * 2U + 1U] = (uint8_t)value;
    }

    (void)BSP_CAN_Send(can_bus, &motor_tx_message);
}

/*------------------------------------------------------同组电机合并成一帧发送------------------------------------------------------*/
void DJI_Motor_Send_Group(BSP_CAN_Bus_e can_bus, DJI_Motor_t *const motors[], uint8_t count, DJI_Control_Mode_e control_mode)
{
    DJI_CAN_Data_t *can_data;
    uint8_t send_200 = 0U;
    uint8_t send_1ff = 0U;
    uint8_t send_2ff = 0U;

    if (motors == NULL)
    {
        return;
    }

    if (can_bus == BSP_CAN_BUS_1)
    {
        can_data = &can1_motor_data;
    }
    else if (can_bus == BSP_CAN_BUS_2)
    {
        can_data = &can2_motor_data;
    }
    else if (can_bus == BSP_CAN_BUS_3)
    {
        can_data = &can3_motor_data;
    }
    else
    {
        return;
    }

    for (uint8_t index = 0U; index < count; index++)
    {
        DJI_Motor_Protocol_t protocol;
        int16_t *send_buffer;

        if (motors[index] == NULL)
        {
            continue;
        }

        DJI_Motor_Get_Protocol(motors[index], &protocol);

        if (protocol.send_id == DJI_SEND_ID_200)
        {
            send_buffer = can_data->send_200;
            send_200 = 1U;
        }
        else if (protocol.send_id == DJI_SEND_ID_1FF)
        {
            send_buffer = can_data->send_1ff;
            send_1ff = 1U;
        }
        else
        {
            send_buffer = can_data->send_2ff;
            send_2ff = 1U;
        }

        send_buffer[protocol.send_slot] = DJI_Motor_Control_Calc(motors[index], control_mode, protocol.output_max);
        can_data->feedback_map[protocol.feedback_id - DJI_FEEDBACK_ID_MIN] = motors[index];
    }

    if (send_200 != 0U)
    {
        DJI_CAN_Send_Frame(can_bus, DJI_SEND_ID_200, can_data->send_200);
    }
    if (send_1ff != 0U)
    {
        DJI_CAN_Send_Frame(can_bus, DJI_SEND_ID_1FF, can_data->send_1ff);
    }
    if (send_2ff != 0U)
    {
        DJI_CAN_Send_Frame(can_bus, DJI_SEND_ID_2FF, can_data->send_2ff);
    }
}

/*---------------------------------------------------------------上层发送接口---------------------------------------------------------------*/
void CAN1_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode)
{
    DJI_Motor_t *motors[1] = {motor};

    DJI_Motor_Send_Group(BSP_CAN_BUS_1, motors, 1U, control_mode);
}

void CAN2_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode)
{
    DJI_Motor_t *motors[1] = {motor};

    DJI_Motor_Send_Group(BSP_CAN_BUS_2, motors, 1U, control_mode);
}

void CAN3_Send_DJI_Motor(DJI_Motor_t *motor, DJI_Control_Mode_e control_mode)
{
    DJI_Motor_t *motors[1] = {motor};

    DJI_Motor_Send_Group(BSP_CAN_BUS_3, motors, 1U, control_mode);
}

/*-----------------------------------------------------按ID取3508对象，0表示未配置-----------------------------------------------------*/
DJI_Motor_t *DJI_Motor_Get_M3508(uint8_t motor_id)
{
    switch (motor_id)
    {
        case 1U: return &motor_3508.ID1;
        case 2U: return &motor_3508.ID2;
        case 3U: return &motor_3508.ID3;
        case 4U: return &motor_3508.ID4;
        case 5U: return &motor_3508.ID5;
        case 6U: return &motor_3508.ID6;
        case 7U: return &motor_3508.ID7;
        case 8U: return &motor_3508.ID8;
        default: return NULL;
    }
}

/*-----------------------------------------------------------更新电机累计机械角度-----------------------------------------------------------*/
static void DJI_Motor_Total_Angle_Update(DJI_Motor_t *motor)
{
    int32_t delta;

    if (motor->first_receive == 0U)
    {
        motor->first_receive = 1U;
        motor->last_ecd      = motor->ecd;
        return;
    }

    delta = (int32_t)motor->ecd - motor->last_ecd;

    if (delta > 4096)
    {
        delta -= 8192;
    }
    else if (delta < -4096)
    {
        delta += 8192;
    }

    motor->total_ecd += delta;
    motor->last_ecd = motor->ecd;
}

/*--------------------------------------------------------------解析电机反馈数据--------------------------------------------------------------*/
static void DJI_Motor_Feedback_Update(DJI_Motor_t *motor, const uint8_t receive_data[8])
{
    motor->ecd     = ((uint16_t)receive_data[0] << 8) | receive_data[1];
    motor->speed   = (int16_t)(((uint16_t)receive_data[2] << 8) | receive_data[3]);
    motor->current = (int16_t)(((uint16_t)receive_data[4] << 8) | receive_data[5]);

    if (motor->motor_type == DJI_MOTOR_M2006)
    {
        motor->temperature = 0U;
        motor->error_code  = receive_data[7];
    }
    else
    {
        motor->temperature = receive_data[6];
        motor->error_code  = 0U;
    }

    DJI_Motor_Total_Angle_Update(motor);
}

/*------------------------------------------------------------接收并解析BSP CAN报文------------------------------------------------------------*/
static void DJI_Motor_CAN_RxCallback(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *receive_message)
{
    DJI_CAN_Data_t *can_data;
    DJI_Motor_t *motor;
    if ((receive_message == NULL) || (receive_message->length != 8U))
    {
        return;
    }

    if (can_bus == BSP_CAN_BUS_1)
    {
        can_data = &can1_motor_data;
    }
    else if (can_bus == BSP_CAN_BUS_2)
    {
        can_data = &can2_motor_data;
    }
    else if (can_bus == BSP_CAN_BUS_3)
    {
        can_data = &can3_motor_data;
    }
    else
    {
        return;
    }

    if ((receive_message->id < DJI_FEEDBACK_ID_MIN) || (receive_message->id > DJI_FEEDBACK_ID_MAX))
    {
        return;
    }

    motor = can_data->feedback_map[receive_message->id - DJI_FEEDBACK_ID_MIN];

    if (motor != NULL)
    {
        DJI_Motor_Feedback_Update(motor, receive_message->data);
    }
}

/*---------------------------------------------------------------DJI电机初始化---------------------------------------------------------------*/
void DJI_Motor_Init(void)
{
    /*三路CAN共用同一个DJI反馈解析函数，由BSP根据实际接收总线传入can_bus*/
    (void)BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_1, DJI_Motor_CAN_RxCallback);
    (void)BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_2, DJI_Motor_CAN_RxCallback);
    (void)BSP_CAN_RegisterRxCallback(BSP_CAN_BUS_3, DJI_Motor_CAN_RxCallback);
}
