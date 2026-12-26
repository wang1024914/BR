#include "Chassis_lift.h"
#include "Chassis_lift_config.h"
#include "rs02_motor.h"
#include <math.h>

enum { IDLE, ENABLING, MOVING, HOLDING, ABORTED };
enum { NO_FAULT, CAN_ERROR, MOTOR_FAULT, FEEDBACK_LOST, LIMIT, SKEW, TIMEOUT, USER_STOP };
enum { CORNERS = 4 };

/* ID 1..4 分别是右前、右后、左后、左前。 */
static const float direction[CORNERS] = {1.0f, -1.0f, 1.0f, -1.0f};
static float zero[CORNERS], filtered_velocity[CORNERS];
static uint32_t phase_ms, settle_ms;
static float settle_min[CORNERS], settle_max[CORNERS];

static float goal_mm, target_speed_mm_s;
volatile uint32_t chassis_lift_state, chassis_lift_fault;
volatile float chassis_lift_height_mm[CORNERS], chassis_lift_torque_nm[CORNERS];
volatile float chassis_lift_target_mm;

static float Clamp(float value, float lo, float hi)
{
    return fmaxf(lo, fminf(value, hi));
}

static unsigned prepared;
volatile float chassis_lift_speed_mm_s[CORNERS];

static void ZeroSpeed(void)
{
    for (unsigned i = 0; i < CORNERS; i++)
    {
        chassis_lift_speed_mm_s[i] = 0.0f;
        (void)RS02_SetSpeed(i + 1U, 0.0f);
    }
}

static void StopBeforeRise(unsigned fault)
{
    for (unsigned i = 0; i < CORNERS; i++) { (void)RS02_Stop(i + 1U); }
    chassis_lift_fault = fault;
    chassis_lift_state = ABORTED;
}

static void HoldHere(unsigned fault)
{
    /* 冻结公共目标，避免把倾斜时的四个高度当作各自零点。 */
    target_speed_mm_s = 0.0f;
    chassis_lift_fault = fault;
    chassis_lift_state = HOLDING;
}

bool Chassis_Lift_Move(float mm)
{
    if (!(mm >= 0.0f && mm <= LIFT_TRAVEL_MM) || chassis_lift_fault) { return false; }
    if (chassis_lift_state == IDLE)
    {
        if (mm == 0.0f) { return true; }
        prepared = 0;
        chassis_lift_state = ENABLING;
    }
    else if (chassis_lift_state == HOLDING) { chassis_lift_state = MOVING; }
    else { return false; }
    goal_mm = mm;
    settle_ms = 0U;
    phase_ms = HAL_GetTick();
    return true;
}

bool Chassis_Lift_At(float mm)
{
    if (chassis_lift_state == IDLE) { return mm == 0.0f; }
    return !chassis_lift_fault && chassis_lift_state == HOLDING && goal_mm == mm &&
           settle_ms && HAL_GetTick() - settle_ms >= LIFT_SETTLE_MS;
}

bool Chassis_Lift_Fault(void) { return chassis_lift_fault != NO_FAULT; }

void Chassis_Lift_Stop(void)
{
    if (chassis_lift_state == ENABLING) { StopBeforeRise(USER_STOP); }
    else if (chassis_lift_state == MOVING) { HoldHere(USER_STOP); }
}

void Chassis_Lift_Update(void)
{
    static uint32_t last;
    const uint32_t now = HAL_GetTick();
    if (chassis_lift_state == IDLE || chassis_lift_state == ABORTED || now - last < LIFT_PERIOD_MS) { return; }
    last = now;
    /* 每周期配置一台，四台均回读通过后统一使能。 */
    if (chassis_lift_state == ENABLING && prepared <= CORNERS)
    {
        if (now - phase_ms >= LIFT_ARM_TIMEOUT_MS) { StopBeforeRise(FEEDBACK_LOST); return; }
        if (prepared < CORNERS)
        {
            if (RS02_PrepareSpeed(++prepared, LIFT_SPEED_CURRENT_A, LIFT_MAX_TORQUE_NM,
                                  LIFT_CAN_TIMEOUT_MS) != BSP_CAN_OK) { StopBeforeRise(CAN_ERROR); }
            return;
        }
        for (unsigned id = 1; id <= CORNERS; id++) { if (!RS02_SpeedReady(id)) { return; } }
        for (unsigned id = 1; id <= CORNERS; id++)
        {
            if (RS02_Enable(id) != BSP_CAN_OK || RS02_SetSpeed(id, 0.0f) != BSP_CAN_OK)
            { StopBeforeRise(CAN_ERROR); return; }
        }
        prepared++;
        return;
    }
    RS02_Feedback_t angle[CORNERS];
    bool valid[CORNERS];
    bool ready = true, motor_fault = false;
    for (unsigned i = 0; i < CORNERS; i++)
    {
        (void)RS02_ReadMechPos(i + 1U);
        valid[i] = RS02_GetFeedback(i + 1U, &angle[i]) &&
                   HAL_GetTick() - angle[i].last_rx_ms <= LIFT_FEEDBACK_MS &&
                   angle[i].mech_ms && HAL_GetTick() - angle[i].mech_ms <= LIFT_FEEDBACK_MS;
        motor_fault = motor_fault || (valid[i] && angle[i].fault);
        valid[i] = valid[i] && angle[i].state == 2U && angle[i].fault == 0U;
        ready = ready && valid[i];
    }
    if (chassis_lift_state == ENABLING)
    {
        if (motor_fault) { StopBeforeRise(MOTOR_FAULT); return; }
        if (!ready)
        {
            if (now - phase_ms >= LIFT_ARM_TIMEOUT_MS) { StopBeforeRise(FEEDBACK_LOST); }
            return;
        }
        for (unsigned i = 0; i < CORNERS; i++)
        {
            zero[i] = angle[i].mech_rad;  // 首次使能时四角须在最低位，之后一直沿用
        }
        chassis_lift_state = MOVING;
        phase_ms = now;
    }

    const float dt = LIFT_PERIOD_MS * 0.001f;
    float lowest = INFINITY, highest = -INFINITY;
    bool reached = ready && chassis_lift_target_mm == goal_mm;
    for (unsigned i = 0; i < CORNERS; i++)
    {
        if (!valid[i]) { continue; }
        const float height = direction[i] * (angle[i].mech_rad - zero[i]) * LIFT_MM_PER_RAD;
        chassis_lift_height_mm[i] = height;
        const float speed = direction[i] * angle[i].speed_rad_s;
        filtered_velocity[i] += LIFT_SPEED_ALPHA * (speed - filtered_velocity[i]);
        lowest = fminf(lowest, height);
        highest = fmaxf(highest, height);
        if (reached)
        {
            /* 按计圈角的实际位移判稳，避免瞬时测速噪声反复清零计时。 */
            settle_min[i] = settle_ms ? fminf(settle_min[i], height) : height;
            settle_max[i] = settle_ms ? fmaxf(settle_max[i], height) : height;
            reached = fabsf(height - goal_mm) <= LIFT_TOL_MM &&
                      settle_max[i] - settle_min[i] <= LIFT_SETTLE_SPAN_MM &&
                      fabsf(filtered_velocity[i]) <= LIFT_SETTLE_RAD_S;
        }
    }

    if (!reached) { settle_ms = 0U; }
    else if (!settle_ms) { settle_ms = now; }

    if (!chassis_lift_fault)
    {
        if (!ready) { HoldHere(motor_fault ? MOTOR_FAULT : FEEDBACK_LOST); }
        else if (highest - lowest > LIFT_MAX_SKEW_MM) { HoldHere(SKEW); }
        else if (lowest < -LIFT_TOL_MM || highest > LIFT_TRAVEL_MM + LIFT_TOL_MM) { HoldHere(LIMIT); }
        else if (highest > chassis_lift_target_mm + LIFT_MAX_SKEW_MM ||
                 lowest < chassis_lift_target_mm - LIFT_MAX_SKEW_MM) { HoldHere(LIMIT); }
        else if (chassis_lift_state == MOVING)
        {
            if (now - phase_ms >= LIFT_TIMEOUT_MS) { HoldHere(TIMEOUT); }
            else if (reached && now - settle_ms >= LIFT_SETTLE_MS)
            {
                HoldHere(NO_FAULT);
            }
            else
            {
                const float pos = chassis_lift_target_mm;
                const float remaining = fabsf(goal_mm - pos);
                const float limit = LIFT_SPEED_MM_S;
                const float lead = LIFT_START_LEAD_MM;
                const float room = goal_mm > pos ? lowest + lead - pos : pos - highest + lead;
                const float speed = fminf(limit, fabsf(target_speed_mm_s) + LIFT_ACCEL_MM_S2 * dt);
                const float brake = sqrtf(2.0f * LIFT_DECEL_MM_S2 * remaining);
                const float step = Clamp(fminf(speed, brake) * dt, 0.0f, fmaxf(room, 0.0f));
                chassis_lift_target_mm = step >= remaining ? goal_mm : pos + copysignf(step, goal_mm - pos);
                target_speed_mm_s = (chassis_lift_target_mm - pos) / dt;
            }
        }
    }

    if (chassis_lift_fault) { ZeroSpeed(); return; }
    for (unsigned i = 0; i < CORNERS; i++)
    {
        /* 公共速度前馈 + 各角位置误差，等价于整体跟随与四角调平。 */
        const float gap = chassis_lift_target_mm - target_speed_mm_s * dt - chassis_lift_height_mm[i];
        const float trim = Clamp(gap * LIFT_SPEED_KP_S, -LIFT_SPEED_TRIM_MM_S, LIFT_SPEED_TRIM_MM_S);
        float ref = target_speed_mm_s == 0.0f && fabsf(gap) < LIFT_HOLD_BAND_MM ? 0.0f :
                          Clamp(target_speed_mm_s + trim, -LIFT_SPEED_MM_S, LIFT_SPEED_MM_S);
        /* 预留响应距离 v*t，按每角剩余距离限制接近终点的速度。 */
        const float distance = goal_mm - chassis_lift_height_mm[i];
        if (ref * target_speed_mm_s > 0.0f || ref * distance > 0.0f)
        {
            const float lag = LIFT_DECEL_MM_S2 * LIFT_BRAKE_DELAY_S;
            const float cap = sqrtf(lag * lag + 2.0f * LIFT_DECEL_MM_S2 * (ref * distance > 0.0f ? fabsf(distance) : 0.0f)) - lag;
            ref = copysignf(fminf(fabsf(ref), cap), ref);
        }
        const float prev = chassis_lift_speed_mm_s[i], step = LIFT_ACCEL_MM_S2 * dt;
        chassis_lift_speed_mm_s[i] = Clamp(ref, prev - step, prev + step);
        chassis_lift_torque_nm[i] = angle[i].torque_nm;
        if (RS02_SetSpeed(i + 1U, direction[i] * chassis_lift_speed_mm_s[i] / LIFT_MM_PER_RAD) != BSP_CAN_OK)
        {
            HoldHere(CAN_ERROR);
            ZeroSpeed();
            return;
        }
    }
}
