#ifndef DM4340P_H
#define DM4340P_H
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool parameters_ready;
    bool position_valid;
    bool feedback_valid;
    uint8_t error;
    uint32_t last_position_ms;
    uint32_t last_feedback_ms;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    float p_max_rad;
    float v_max_rad_s;
    float t_max_nm;
} DM4340P_Status_t;

/* 设备层仅负责 ID6 的参数读取、反馈和 MIT 力矩发送。 */
bool DM4340P_Init(void);
void DM4340P_Update(void);
void DM4340P_GetStatus(DM4340P_Status_t *out);
bool DM4340P_Enable(void);
bool DM4340P_SendTorque(float torque_nm);
#endif
