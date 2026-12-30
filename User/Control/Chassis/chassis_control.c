/* 麦轮底盘：手动平地行驶与爬升共用电机输出，斜坡仅用于手动行驶。 */
#include "chassis_control.h"
#include "board_config.h"
#include "climb.h"
#include "climb_config.h"
#include "dji_motor.h"
#include "remote_revice.h"
#include "mecanum.h"
#include <math.h>

static float StickRatio(int16_t input)
{
    return fmaxf(-1.0f, fminf(1.0f, (float)input / CHASSIS_STICK_FULL));
}

static void ManualRamp(float rpm[4], float accel[4], bool manual)
{
    static float previous[4];
    static uint32_t last_ms;
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - last_ms;
    last_ms = now;
    if (!manual)
    {
        /* 停止、失联、缺反馈或进入爬升时直接使用本周期指令，绝不沿用手动余速。 */
        for (unsigned i = 0; i < 4; ++i) { previous[i] = 0.0f; }
        return;
    }

    /* 补偿后的最大电机转速决定四轮公共倍率，避免单轮截断改变运动方向。 */
    float peak = CHASSIS_MOTOR_MAX_RPM;
    for (unsigned i = 0; i < 4; ++i) { peak = fmaxf(peak, fabsf(rpm[i])); }
    const float scale = CHASSIS_MOTOR_MAX_RPM / peak;
    const uint32_t dt_ms = elapsed > CHASSIS_RAMP_MAX_DT_MS ? CHASSIS_RAMP_MAX_DT_MS : elapsed;
    const float dt = (float)dt_ms * 0.001f;

    /* 四轮沿同一比例逼近新目标。换向时先减至零，下一周期再反向加速。 */
    float fraction = 1.0f;
    for (unsigned i = 0; i < 4; ++i)
    {
        rpm[i] *= scale;
        const float delta = rpm[i] - previous[i];
        float step = CHASSIS_MOTOR_ACCEL_RPM_S * dt;
        if (previous[i] * delta < 0.0f)
        {
            step = fminf(CHASSIS_MOTOR_DECEL_RPM_S * dt, fabsf(previous[i]));
        }
        if (fabsf(delta) > step) { fraction = fminf(fraction, step / fabsf(delta)); }
    }
    for (unsigned i = 0; i < 4; ++i)
    {
        if (fraction < 1.0f)
        {
            const float next = previous[i] + fraction * (rpm[i] - previous[i]);
            /* 换向过零时消除小于电机指令分辨率的残差，避免它反复限制公共倍率。 */
            rpm[i] = (previous[i] * rpm[i] < 0.0f && fabsf(next) < 1.0f) ? 0.0f : next;
        }
        // 使用斜坡后的浮点目标，避免整数转速量化放大加速度噪声。
        if (dt > 0.0f && previous[i] * rpm[i] > 0.0f)
        {
            accel[i] = (rpm[i] - previous[i]) / dt;
        }
        previous[i] = rpm[i];
    }
}

// 去掉各轮静态标定，按麦轮正解提取横向偏移和额外旋转。
static float Chassis_Trim(const float speed[4], float *vx, float *vy)
{
    float v[4], dx, dy, spin;
    float cross, peak, gain;
    const float x = *vx, y = *vy;
    const float arm = (chassis_config.wheelbase_mm + chassis_config.track_mm) * 0.5f;

    for (int i = 0; i < 4; ++i)
    {
        v[i] = speed[i] / chassis_config.wheel_scale[i];
    }

    dx = (v[0] + v[1] + v[2] + v[3]) * 0.25f;
    dy = (-v[0] + v[1] + v[2] - v[3]) * 0.25f;
    spin = (-v[0] + v[1] - v[2] + v[3]) * 0.25f;

    // 静止和换向尚未完成时不沿用旧方向的偏差。
    if (x * dx + y * dy <= 0.0f)
    {
        return 0.0f;
    }

    // 投影到指令的垂线，避免把正常加速时的纵向滞后当作跑偏。
    cross = (x * dy - y * dx) / (x * x + y * y);
    dx = y * cross;
    dy = -x * cross;
    peak = fabsf(dx) + fabsf(dy) + fabsf(spin);
    gain = CHASSIS_TRIM_GAIN;
    if (peak * gain > CHASSIS_TRIM_MAX_MM_S)
    {
        gain = CHASSIS_TRIM_MAX_MM_S / peak;
    }

    *vx += gain * dx;
    *vy += gain * dy;
    return -gain * spin / arm;
}

void Chassis_Control_Update(void)
{
    static bool manual_ready;
    static uint32_t previous_session;
    ELRS_t rc;
    uint32_t session;
    const bool valid = RC_Read(&rc, &session);
    const bool online = valid && session == previous_session;
    previous_session = session;

    const float rpm_per_mm_s = 60.0f * chassis_config.gear_ratio / (PI * chassis_config.wheel_dia_mm);
    DJI_Motor_t *motors[4];
    float feedback[4] = {0};
    bool fresh = true;
    for (unsigned i = 0; i < 4; ++i)
    {
        DJI_Motor_t *motor = DJI_Motor_Get_M3508(chassis_config.motor_id[i]);
        motors[i] = motor;
        const uint32_t rx_ms = motor ? motor->last_rx_ms : 0U;
        if (!motor || !motor->first_receive || HAL_GetTick() - rx_ms > CLIMB_WHEEL_RX_MS)
        {
            fresh = false;
            continue;
        }
        feedback[i] = (float)motor->speed * chassis_config.wheel_dir[i] / rpm_per_mm_s;
    }

    float vx, vy = 0.0f, wz = 0.0f;
    const bool occupied = Climb_Update(&rc, online, fresh, feedback, CLIMB_DOWN_NONE, &vx);
    const bool manual = !occupied && manual_ready;
    if (occupied)
    {
        manual_ready = false;
    }
    else if (!manual_ready)
    {
        /* 上电、重连、解除停止或结束爬升，松开 E 即可。 */
        manual_ready = rc.E == RC_LOW;
    }
    else
    {
        // 左摇杆上下为前后、左右为平移，右摇杆左右为自转；ch1 负值左转，ch4 负值左平移
        vx = StickRatio(rc.left_y) * CHASSIS_VX_MAX_MM_S;
        vy = -StickRatio(rc.left_x) * CHASSIS_VY_MAX_MM_S;
        wz = -StickRatio(rc.right_x) * CHASSIS_WZ_MAX_RAD_S;
    }

    float wheel_mm_s[4], rpm[4];
    if (manual && !rc.right_x && (rc.left_x || rc.left_y))
    {
        wz = Chassis_Trim(feedback, &vx, &vy);
    }

    Mecanum_Solve(vx, vy, wz, chassis_config.wheelbase_mm, chassis_config.track_mm, wheel_mm_s);
    for (unsigned i = 0; i < 4; ++i)
    {
        rpm[i] = wheel_mm_s[i] * rpm_per_mm_s * chassis_config.wheel_dir[i] * chassis_config.wheel_scale[i];
    }
    float accel[4] = {0};
    ManualRamp(rpm, accel, manual);
    for (unsigned i = 0; i < 4; ++i)
    {
        if (!motors[i]) { continue; }
        motors[i]->target_speed = (int16_t)rpm[i];
        PID_t *pid = motors[i]->speed_pid;
        // 低速停车区只保留原有制动，爬升和失联不沿用手动前馈。
        pid->feed = 0.0f;
        if (manual && fabsf((float)motors[i]->target_speed) > CHASSIS_SPEED_I_RESET_RPM)
        {
            pid->feed = pid->kv * rpm[i] + pid->ka * accel[i];
        }
    }
    /* 缺反馈时不使用旧速度闭环。继续发零电流帧以建立/维持接收映射。 */
    DJI_Motor_Send_Group(chassis_config.can_bus, motors, 4U, fresh ? SPEED_CONTROL : ZERO_CURRENT);
}
