#include "mecanum.h"

void Mecanum_Solve(float vx, float vy, float wz,
                   float wheelbase_mm, float track_mm,
                   float wheel_mm_s[4])
{
    // 轮子到旋转中心的等效力臂，取轴距与轮距之和的一半
    float k = (wheelbase_mm + track_mm) / 2.0f;

    wheel_mm_s[0] = vx - vy - wz * k;   // 左前
    wheel_mm_s[1] = vx + vy + wz * k;   // 右前
    wheel_mm_s[2] = vx + vy - wz * k;   // 左后
    wheel_mm_s[3] = vx - vy + wz * k;   // 右后
}
