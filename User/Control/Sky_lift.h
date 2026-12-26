#ifndef SKY_LIFT_H
#define SKY_LIFT_H
#include <stdbool.h>

typedef enum
{
    SKY_LIFT_WAITING,
    SKY_LIFT_ENABLING,
    SKY_LIFT_HOMING_TOP,
    SKY_LIFT_DESCENDING,
    SKY_LIFT_SETTLING,
    SKY_LIFT_HOLDING,
    SKY_LIFT_FAULT
} Sky_Lift_State_t;

typedef enum
{
    SKY_LIFT_ERROR_NONE,
    SKY_LIFT_ERROR_DEVICE,
    SKY_LIFT_ERROR_OFFLINE,
    SKY_LIFT_ERROR_ENABLE,
    SKY_LIFT_ERROR_TIMEOUT,
    SKY_LIFT_ERROR_TRAVEL,
    SKY_LIFT_ERROR_DESCENT_BLOCKED,
    SKY_LIFT_ERROR_CAN,
    SKY_LIFT_ERROR_HOME_UNSTABLE,
    SKY_LIFT_ERROR_EXTENSION
} Sky_Lift_Error_t;

typedef struct
{
    Sky_Lift_State_t state;
    Sky_Lift_Error_t error;
    bool homed;
    float position_rad;
    float top_reference_rad;
    float low_target_rad;
    float command_rad;
    float torque_nm;
} Sky_Lift_Status_t;

/* 由 Sky_Gripper_Init 统一调用；任务中自动执行寻上端→降软件低位→保持。 */
void Sky_Lift_Init(void);
void Sky_Lift_Update(bool extension_clear);
void Sky_Lift_GetStatus(Sky_Lift_Status_t *out);
/* 回零后从当前位置运动；offset 为距上端向下的角度，单位 rad。 */
bool Sky_Lift_MoveBelowTop(float offset_rad);
void Sky_Lift_Hold(void);
#endif
