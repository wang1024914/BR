#include "climb.h"
#include "climb_config.h"
#include "Chassis_lift.h"
#include "board_config.h"
#include "chassis_control.h"
#include "dji_motor.h"
#include <math.h>

typedef struct
{
    float front_mm;
    float rear_mm;
    signed char drive;
    float distance_mm;
} Climb_Step_t;

static const Climb_Step_t step[] =
{
    /* 上升 L1→L2（后轮先上，倒车）：后支撑、后支撑杆上 L2、后支撑落面、抬后轮、后移、抬前轮、前支撑、前移 */
    [CLIMB_IDLE]             = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f},
    [CLIMB_REAR_SUPPORT]     = {CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, 0,  0.0f},
    [CLIMB_REAR_ON]          = {CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, -1, CLIMB_REAR_ON_MM},
    [CLIMB_REAR_LOWER]       = {CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_SUPPORT_MM, 0,  0.0f},
    [CLIMB_LIFT_REAR]        = {CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_WHEEL_MM,  0,  0.0f},
    [CLIMB_REAR_ADVANCE]     = {CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_WHEEL_MM,  -1, CLIMB_REAR_ADVANCE_MM},
    [CLIMB_LIFT_FRONT]       = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f},
    [CLIMB_FRONT_SUPPORT]    = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,  -1, CLIMB_FRONT_SUPPORT_MM},
    [CLIMB_FRONT_ADVANCE]    = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,  -1, CLIMB_FRONT_ADVANCE_MM},
    [CLIMB_DONE]             = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f},
    /* 下降 L2→L1（前进）：前进出边、前轮落地前进、前组下降、后轮出边前进、后组下降、底盘回落 */
    [CLIMB_DOWN_EDGE]        = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   1,  CLIMB_DOWN_EDGE_MM},
    [CLIMB_DOWN_FRONT_DRIVE] = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   1,  CLIMB_DOWN_FRONT_DRIVE_MM},
    [CLIMB_DOWN_FRONT_LOWER] = {CLIMB_SUPPORT_MM, CLIMB_WHEEL_MM,   0,  0.0f},
    [CLIMB_DOWN_REAR_DRIVE]  = {CLIMB_SUPPORT_MM, CLIMB_WHEEL_MM,   1,  CLIMB_DOWN_REAR_DRIVE_MM},
    [CLIMB_DOWN_REAR_LOWER]  = {CLIMB_SUPPORT_MM, CLIMB_SUPPORT_MM, 0,  0.0f},
    [CLIMB_DOWN_LOWER]       = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f},
    [CLIMB_DOWN_DONE]        = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f}
};

static Climb_Stage_e stage;
static float lift_front_mm, lift_rear_mm;
static float driven_mm;
static uint32_t last_ms;

/* 四轮实际轮面速度取平均，换算成车体前进方向速度 mm/s；打滑或悬空时会有偏差。 */
static float Climb_ForwardSpeed(void)
{
    const float rpm_per_mm_s = 60.0f * chassis_config.gear_ratio / (PI * chassis_config.wheel_dia_mm);
    float speed = 0.0f;
    uint8_t count = 0U;
    DJI_Motor_t *motor;

    for (uint8_t index = 0U; index < 4U; index++)
    {
        motor = DJI_Motor_Get_M3508(chassis_config.motor_id[index]);
        if (motor == NULL)
        {
            continue;
        }
        speed += (float)motor->speed / rpm_per_mm_s * (float)chassis_config.wheel_dir[index];
        count++;
    }

    return count ? speed / (float)count : 0.0f;
}

static void Climb_Next(void)
{
    stage = (Climb_Stage_e)(stage + 1);
    driven_mm = 0.0f;
}

void Climb_Init(void)
{
    stage = CLIMB_IDLE;
    lift_front_mm = CLIMB_WHEEL_MM;
    lift_rear_mm = CLIMB_WHEEL_MM;
    driven_mm = 0.0f;
}

bool Climb_Start(void)
{
    if (stage != CLIMB_IDLE || !Chassis_Lift_AtGroups(CLIMB_WHEEL_MM, CLIMB_WHEEL_MM))
    {
        return false;
    }
    stage = CLIMB_REAR_SUPPORT;
    driven_mm = 0.0f;
    last_ms = HAL_GetTick();
    return true;
}

/* 只允许在完成一次上 L2 后下 L2，避免在 L1 误触发时倒车坠落。 */
bool Climb_StartDown(void)
{
    if (stage != CLIMB_DONE || !Chassis_Lift_AtGroups(CLIMB_WHEEL_MM, CLIMB_WHEEL_MM))
    {
        return false;
    }
    stage = CLIMB_DOWN_EDGE;
    driven_mm = 0.0f;
    last_ms = HAL_GetTick();
    return true;
}

void Climb_Stop(void)
{
    if (stage == CLIMB_IDLE || stage == CLIMB_DONE || stage == CLIMB_DOWN_DONE || stage == CLIMB_FAULT)
    {
        return;
    }
    Chassis_AutoRelease();
    Chassis_Lift_Stop();
    stage = CLIMB_FAULT;
}

Climb_Stage_e Climb_GetStage(void)
{
    return stage;
}

void Climb_Update(void)
{
    const uint32_t now = HAL_GetTick();
    float dt = (float)(now - last_ms) * 0.001f;
    const Climb_Step_t *s;

    last_ms = now;

    if (stage == CLIMB_IDLE || stage == CLIMB_DONE || stage == CLIMB_DOWN_DONE || stage == CLIMB_FAULT)
    {
        return;
    }
    if (dt > 0.1f)
    {
        dt = 0.1f;
    }
    if (Chassis_Lift_Fault())
    {
        Chassis_AutoRelease();
        stage = CLIMB_FAULT;
        return;
    }

    s = &step[stage];

    if (s->front_mm != lift_front_mm || s->rear_mm != lift_rear_mm)
    {
        if (!Chassis_Lift_MoveGroups(s->front_mm, s->rear_mm))
        {
            Chassis_AutoRelease();
            stage = CLIMB_FAULT;
            return;
        }
        lift_front_mm = s->front_mm;
        lift_rear_mm = s->rear_mm;
    }

    if (s->drive != 0)
    {
        Chassis_AutoDrive((float)s->drive * CLIMB_DRIVE_SPEED_MM_S);
        driven_mm += fabsf(Climb_ForwardSpeed()) * dt;
        if (driven_mm >= s->distance_mm)
        {
            Chassis_AutoRelease();
            Climb_Next();
        }
        return;
    }

    if (Chassis_Lift_AtGroups(s->front_mm, s->rear_mm))
    {
        Climb_Next();
    }
}
