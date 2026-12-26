#include "chassis_control.h"
#include "board_config.h"
#include "dji_motor.h"
#include "remote_revice.h"
#include "mecanum.h"

#define CHASSIS_STICK_FULL      960.0f                  //CRSF摇杆中位到满量程
#define CHASSIS_VX_MAX_MM_S     1200.0f                 //前进最大线速度
#define CHASSIS_VY_MAX_MM_S     1200.0f                 //横移最大线速度
#define CHASSIS_WZ_MAX_RAD_S    2.0f                    //最大角速度

static unsigned char auto_drive;
static float auto_vx_mm_s;

void Chassis_AutoDrive(float vx_mm_s)
{
    auto_drive = 1U;
    auto_vx_mm_s = vx_mm_s;
}

void Chassis_AutoRelease(void)
{
    auto_drive = 0U;
    auto_vx_mm_s = 0.0f;
}

/*--------------------------------------------------麦轮底盘控制------------------------------------------------------------*/
void Chassis_Control_Update(void)
{
    float vx;
    float vy;
    float wz;
    float rpm_per_mm_s;
    float wheel_mm_s[4];
    DJI_Motor_t *motors[4];
    uint8_t count = 0U;

    // 爬升流程接管时只给前进/后退速度；否则按遥控摇杆解算
    if (auto_drive)
    {
        vx = auto_vx_mm_s;
        vy = 0.0f;
        wz = 0.0f;
    }
    else
    {
        // 左摇杆上下为前后、左右为平移，右摇杆左右为自转；ch1 负值左转，ch4 负值左平移
        vx = (float)Elrs.left_y / CHASSIS_STICK_FULL * CHASSIS_VX_MAX_MM_S;
        vy = -(float)Elrs.left_x / CHASSIS_STICK_FULL * CHASSIS_VY_MAX_MM_S;
        wz = -(float)Elrs.right_x / CHASSIS_STICK_FULL * CHASSIS_WZ_MAX_RAD_S;
    }

    // x 向前、y 向左、wz 逆时针为正，轮序 LF、RF、LB、RB；麦轮装成 O 型时把 vy 取反
    Mecanum_Solve(vx, vy, wz,
                  chassis_config.wheelbase_mm, chassis_config.track_mm,
                  wheel_mm_s);

    // 轮面线速度先换成轮子转速，再乘减速比得到 3508 转子转速
    rpm_per_mm_s = 60.0f * chassis_config.gear_ratio / (PI * chassis_config.wheel_dia_mm);

    for (uint8_t index = 0U; index < 4U; index++)
    {
        DJI_Motor_t *motor = DJI_Motor_Get_M3508(chassis_config.motor_id[index]);

        if (motor == NULL)
        {
            continue;
        }

        motor->target_speed = (int16_t)(wheel_mm_s[index] * rpm_per_mm_s *
                                        (float)chassis_config.wheel_dir[index] *
                                        chassis_config.wheel_scale[index]);
        motors[count] = motor;
        count++;
    }

    if (count != 0U)
    {
        DJI_Motor_Send_Group(chassis_config.can_bus, motors, count, SPEED_CONTROL);
    }
}
