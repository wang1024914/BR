#pragma once
#include <stdbool.h>

/* 由同一电机任务调用。首次启动须在底盘最低位，目标为相对高度 mm。
 * 前组 = 左前+右前，后组 = 左后+右后；Move 为四角同一目标。 */
bool Chassis_Lift_MoveGroups(float front_mm, float rear_mm);
bool Chassis_Lift_Move(float mm);
bool Chassis_Lift_AtGroups(float front_mm, float rear_mm);
bool Chassis_Lift_At(float mm);
bool Chassis_Lift_NearTarget(float mm);
bool Chassis_Lift_Fault(void);
void Chassis_Lift_Stop(void);
void Chassis_Lift_Update(void);
