#pragma once
#include <stdbool.h>

// 底盘任务写入最近一次有效反馈，波形任务按右前、右后、左后、左前顺序读取。
extern volatile float chassis_lift_height_mm[4];
extern volatile float chassis_lift_torque_nm[4];

/* 由同一电机任务调用。首次启动须在底盘最低位，目标为相对高度 mm。
 * 前组 = 左前+右前，后组 = 左后+右后；Move 为四角同一目标。 */
bool Chassis_Lift_MoveGroups(float front_mm, float rear_mm);
bool Chassis_Lift_Move(float mm);
bool Chassis_Lift_AtGroups(float front_mm, float rear_mm);
bool Chassis_Lift_At(float mm);
bool Chassis_Lift_Fault(void);
void Chassis_Lift_Stop(void);
void Chassis_Lift_Update(void);

/* 只允许取消使能阶段的人工停止，或在已验证的原零位恢复。 */
bool Chassis_Lift_ResetStop(void);
