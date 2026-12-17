#ifndef MECANUM_H
#define MECANUM_H

// 麦轮逆解：底盘速度换算成四个轮子的线速度，单位 mm/s
// 轮序固定为 左前、右前、左后、右后；vx 向前为正，vy 向左为正，wz 逆时针为正
void Mecanum_Solve(float vx, float vy, float wz,
                   float wheelbase_mm, float track_mm,
                   float wheel_mm_s[4]);

#endif
