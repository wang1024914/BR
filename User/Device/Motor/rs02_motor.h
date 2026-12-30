#ifndef RS02_MOTOR_H
#define RS02_MOTOR_H

#include "bsp_can.h"

typedef struct
{
    float mech_rad;         // 类型 17，0x7019 负载端计圈角
    uint32_t mech_ms;
    uint8_t mech_valid;    // 收到过有效计圈角，tick 回绕到 0 时仍有效
    float position_rad;
    float speed_rad_s;
    float torque_nm;
    float temperature_c;
    uint8_t fault;          // bit0~5：欠压、过流、过温、磁编码、霍尔、未标定
    uint8_t state;          // 0 复位，1 标定，2 运行
    uint32_t last_rx_ms;
} RS02_Feedback_t;

/* id 为 RS02_MOTOR_IDS 中的实际 CAN ID。初始化只注册回调，不发帧。 */
BSP_CAN_Status_e RS02_Init(void);
BSP_CAN_Status_e RS02_ReadMechPos(uint8_t id);
BSP_CAN_Status_e RS02_Enable(uint8_t id);
BSP_CAN_Status_e RS02_Stop(uint8_t id);
BSP_CAN_Status_e RS02_ClearFault(uint8_t id);  // 同时停止运行
BSP_CAN_Status_e RS02_SetMotionMode(uint8_t id);  // 停机时切换到运控模式
BSP_CAN_Status_e RS02_PrepareSpeed(uint8_t id, float amps, float torque, uint32_t timeout_ms);
uint8_t RS02_SpeedReady(uint8_t id);
BSP_CAN_Status_e RS02_SetSpeed(uint8_t id, float rad_s);
BSP_CAN_Status_e RS02_Control(uint8_t id, float position_rad, float speed_rad_s,
                             float kp, float kd, float torque_nm);
/* 未收到过反馈或参数无效时返回 0，成功时返回 1，时效由调用方根据 last_rx_ms 判断。 */
uint8_t RS02_GetFeedback(uint8_t id, RS02_Feedback_t *out);

#endif
