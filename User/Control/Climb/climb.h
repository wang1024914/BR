#ifndef _CLIMB_H_
#define _CLIMB_H_

#include <stdbool.h>
#include "remote_revice.h"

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
    CLIMB_DOWN_FRONT_OFF,
    CLIMB_DOWN_LOWER,
    CLIMB_DOWN_DONE,
    CLIMB_FAULT
} Climb_Stage_e;

typedef enum
{
    CLIMB_OK = 0, CLIMB_STOPPED, CLIMB_RC_LOST, CLIMB_WHEEL_LOST,
    CLIMB_LIFT_ERROR, CLIMB_NO_PROGRESS, CLIMB_BACKSLIDE, CLIMB_TIMEOUT,
    CLIMB_CONTROL_GAP
} Climb_Fault_e;

// 下楼确认只对本周期等待的动作有效，未接入外部检测时传入无事件。
typedef enum
{
    CLIMB_DOWN_NONE = 0,
    CLIMB_REAR_CLEAR,       // 两只后轮均已出边
    CLIMB_REAR_LOADED,      // 两只后轮均已承重
    CLIMB_FRONT_CLEAR,      // 两只前轮均已出边
    CLIMB_ALL_LOADED,       // 四轮均已承重
    CLIMB_SUPPORT_CLEAR     // 前支撑已完全退出
} Climb_DownEvent_e;

Climb_DownEvent_e Climb_DownRequest(void);
void Climb_Init(void);
/* 返回 true 表示独占底盘，含等待、停机、故障。轮速已换算为车身坐标 mm/s。 */
bool Climb_Update(const ELRS_t *rc, bool online, bool wheels_ok,
                  const float speed[4], Climb_DownEvent_e event, float *vx);
Climb_Stage_e Climb_GetStage(void);
Climb_Fault_e Climb_GetFault(void);
int Climb_DebugCode(void);
float Climb_DistanceMm(void);

#endif
