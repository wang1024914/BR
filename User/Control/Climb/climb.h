#ifndef _CLIMB_H_
#define _CLIMB_H_

#include <stdbool.h>

typedef enum
{
    CLIMB_IDLE = 0,
    /* 上升 L1→L2：后轮先上（倒车） */
    CLIMB_REAR_SUPPORT,
    CLIMB_REAR_ON,
    CLIMB_REAR_LOWER,
    CLIMB_LIFT_REAR,
    CLIMB_REAR_ADVANCE,
    CLIMB_LIFT_FRONT,
    CLIMB_FRONT_SUPPORT,
    CLIMB_FRONT_ADVANCE,
    CLIMB_DONE,
    /* 下降 L2→L1：镜像（前进） */
    CLIMB_DOWN_EDGE,
    CLIMB_DOWN_FRONT_DRIVE,
    CLIMB_DOWN_FRONT_LOWER,
    CLIMB_DOWN_REAR_DRIVE,
    CLIMB_DOWN_REAR_LOWER,
    CLIMB_DOWN_LOWER,
    CLIMB_DOWN_DONE,
    CLIMB_FAULT
} Climb_Stage_e;

void Climb_Init(void);
bool Climb_Start(void);
bool Climb_StartDown(void);
void Climb_Stop(void);
void Climb_Update(void);
Climb_Stage_e Climb_GetStage(void);

#endif
