#ifndef _CLIMB_H_
#define _CLIMB_H_

#include <stdbool.h>

typedef enum
{
    CLIMB_IDLE = 0,
    CLIMB_FRONT_SUPPORT,
    CLIMB_FRONT_ON,
    CLIMB_FRONT_LOWER,
    CLIMB_LIFT_FRONT,
    CLIMB_FORWARD,
    CLIMB_LIFT_REAR,
    CLIMB_REAR_SUPPORT,
    CLIMB_ADVANCE_REAR,
    CLIMB_DONE,
    CLIMB_DOWN_EDGE,
    CLIMB_DOWN_REAR_DRIVE,
    CLIMB_DOWN_REAR_LOWER,
    CLIMB_DOWN_FRONT_DRIVE,
    CLIMB_DOWN_FRONT_LOWER,
    CLIMB_DOWN_LOWER,
    CLIMB_DOWN_DONE,
    CLIMB_FAULT
} Climb_Stage_e;

void Climb_Init(void);
bool Climb_Start(void);
bool Climb_StartDown(void);
bool Climb_IsActive(void);
void Climb_Stop(void);
void Climb_Update(void);
Climb_Stage_e Climb_GetStage(void);

#endif
