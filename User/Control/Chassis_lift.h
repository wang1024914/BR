#pragma once
#include <stdbool.h>

/* 由同一电机任务调用。首次启动须在底盘最低位，目标为相对高度 mm。 */
bool Chassis_Lift_Move(float mm);
bool Chassis_Lift_At(float mm);
bool Chassis_Lift_Fault(void);
void Chassis_Lift_Stop(void);
void Chassis_Lift_Update(void);
