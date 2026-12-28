#include "chassis_control.h"
#include "board_config.h"
#include "dji_motor.h"
#include "remote_revice.h"
#include "mecanum.h"
#include "Sky_gripper.h"
#include "climb.h"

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
void Chassis_Control_Update(int16_t wheels[4])
{
    float vx;
    float vy;
    float wz;
    float rpm_per_mm_s;
    float wheel_mm_s[4];
    DJI_Motor_t *motors[4];
    bool online = Sky_Rc_IsOnline() && chassis_config.can_bus == BSP_CAN_BUS_2;
    for (unsigned i = 0; i < 4; ++i)
    {
        wheels[i] = 0;
        const uint8_t id = chassis_config.motor_id[i];
        motors[i] = DJI_Motor_Get_M3508(id);
        if (id < 4U || id > 7U || !motors[i]->first_receive) { online = false; continue; }
        const uint32_t last_rx = motors[i]->last_rx_ms;
        if (HAL_GetTick() - last_rx > CHASSIS_WHEEL_TIMEOUT_MS) { online = false; }
    }
    if (!online)
    {
        Climb_Stop();
        for (unsigned i = 0; i < 4; ++i)
        {
            if (!motors[i]) { continue; }
            motors[i]->target_speed = motors[i]->current_out = 0;
            PID_Clear(motors[i]->speed_pid);
        }
        return;
    }

    Climb_Update();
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
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        const int16_t forward = Elrs.left_y, lateral = Elrs.left_x, turn = Elrs.right_x;
        __set_PRIMASK(mask);
        vx = (float)forward / CHASSIS_STICK_FULL * CHASSIS_VX_MAX_MM_S;
        vy = -(float)lateral / CHASSIS_STICK_FULL * CHASSIS_VY_MAX_MM_S;
        wz = -(float)turn / CHASSIS_STICK_FULL * CHASSIS_WZ_MAX_RAD_S;
    }

    // x 向前、y 向左、wz 逆时针为正，轮序 LF、RF、LB、RB；麦轮装成 O 型时把 vy 取反
    Mecanum_Solve(vx, vy, wz,
                  chassis_config.wheelbase_mm, chassis_config.track_mm,
                  wheel_mm_s);

    // 轮面线速度先换成轮子转速，再乘减速比得到 3508 转子转速
    rpm_per_mm_s = 60.0f * chassis_config.gear_ratio / (PI * chassis_config.wheel_dia_mm);

    for (uint8_t index = 0U; index < 4U; index++)
    {
        DJI_Motor_t *motor = motors[index];
        motor->target_speed = (int16_t)(wheel_mm_s[index] * rpm_per_mm_s *
                                        (float)chassis_config.wheel_dir[index] *
                                        chassis_config.wheel_scale[index]);
        wheels[motor->motor_id - 4U] = DJI_WheelCurrent(motor);
    }
}
