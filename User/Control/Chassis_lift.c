#include "Chassis_lift.h"
#include "Chassis_lift_config.h"
#include "rs02_motor.h"
#include <math.h>

enum { IDLE, ENABLING, MOVING, HOLDING, ABORTED };
enum { NO_FAULT, CAN_ERROR, MOTOR_FAULT, FEEDBACK_LOST, LIMIT, SKEW, TIMEOUT, USER_STOP };
enum { CORNERS = 4 };
enum { FRONT, REAR, GROUPS = 2 };

/* ID 1..4 分别是右前、右后、左后、左前；前组 = 右前+左前，后组 = 右后+左后。 */
static const float direction[CORNERS] = {1.0f, -1.0f, 1.0f, -1.0f};
static const unsigned char group_of[CORNERS] = {FRONT, REAR, REAR, FRONT};
static const unsigned char group_corner[GROUPS][2] = {{0U, 3U}, {1U, 2U}};
static float zero[CORNERS], filtered_velocity[CORNERS];
static uint32_t phase_ms, settle_ms[GROUPS];
static float settle_min[CORNERS], settle_max[CORNERS];

static float goal_mm[GROUPS], target_speed_mm_s[GROUPS], target_pos_mm[GROUPS];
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
    /* 冻结目标，避免把倾斜时的各组高度当作各自零点。 */
    for (unsigned g = 0; g < GROUPS; g++) { target_speed_mm_s[g] = 0.0f; }
    chassis_lift_fault = fault;
    chassis_lift_state = HOLDING;
    chassis_lift_target_mm = (target_pos_mm[FRONT] + target_pos_mm[REAR]) * 0.5f;
}

bool Chassis_Lift_MoveGroups(float front_mm, float rear_mm)
{
    const float mm[GROUPS] = {front_mm, rear_mm};
    if (!(front_mm >= 0.0f && front_mm <= LIFT_TRAVEL_MM) ||
        !(rear_mm >= 0.0f && rear_mm <= LIFT_TRAVEL_MM) || chassis_lift_fault) { return false; }
    if (chassis_lift_state == IDLE)
    {
        if (front_mm == 0.0f && rear_mm == 0.0f) { return true; }
        prepared = 0;
        chassis_lift_state = ENABLING;
    }
    else if (chassis_lift_state == HOLDING) { chassis_lift_state = MOVING; }
    else { return false; }
    for (unsigned g = 0; g < GROUPS; g++)
    {
        goal_mm[g] = mm[g];
        settle_ms[g] = 0U;
    }
    phase_ms = HAL_GetTick();
    return true;
}

bool Chassis_Lift_Move(float mm) { return Chassis_Lift_MoveGroups(mm, mm); }

static bool NearGroups(float front_mm, float rear_mm)
{
    if (chassis_lift_fault || goal_mm[FRONT] != front_mm || goal_mm[REAR] != rear_mm) { return false; }
    for (unsigned i = 0; i < CORNERS; i++)
    {
        if (fabsf(chassis_lift_height_mm[i] - goal_mm[group_of[i]]) > LIFT_TOL_MM ||
            fabsf(filtered_velocity[i]) > LIFT_SETTLE_RAD_S) { return false; }
    }
    return true;
}

bool Chassis_Lift_NearTarget(float mm)
{
    return (chassis_lift_state == MOVING || chassis_lift_state == HOLDING) && NearGroups(mm, mm);
}

bool Chassis_Lift_AtGroups(float front_mm, float rear_mm)
{
    if (chassis_lift_state == IDLE) { return front_mm == 0.0f && rear_mm == 0.0f; }
    return chassis_lift_state == HOLDING && NearGroups(front_mm, rear_mm);
}

bool Chassis_Lift_At(float mm) { return Chassis_Lift_AtGroups(mm, mm); }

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
    float lowest[GROUPS] = {INFINITY, INFINITY}, highest[GROUPS] = {-INFINITY, -INFINITY};
    bool reached[GROUPS];
    for (unsigned g = 0; g < GROUPS; g++)
    {
        reached[g] = chassis_lift_state == MOVING && ready && target_pos_mm[g] == goal_mm[g];
    }
    for (unsigned i = 0; i < CORNERS; i++)
    {
        if (!valid[i]) { continue; }
        const unsigned char g = group_of[i];
        const float height = direction[i] * (angle[i].mech_rad - zero[i]) * LIFT_MM_PER_RAD;
        chassis_lift_height_mm[i] = height;
        const float speed = direction[i] * angle[i].speed_rad_s;
        filtered_velocity[i] += LIFT_SPEED_ALPHA * (speed - filtered_velocity[i]);
        lowest[g] = fminf(lowest[g], height);
        highest[g] = fmaxf(highest[g], height);
        if (reached[g])
        {
            /* 按计圈角的实际位移判稳，避免瞬时测速噪声反复清零计时。 */
            settle_min[i] = settle_ms[g] ? fminf(settle_min[i], height) : height;
            settle_max[i] = settle_ms[g] ? fmaxf(settle_max[i], height) : height;
            reached[g] = fabsf(height - goal_mm[g]) <= LIFT_TOL_MM &&
                         settle_max[i] - settle_min[i] <= LIFT_SETTLE_SPAN_MM &&
                         fabsf(filtered_velocity[i]) <= LIFT_SETTLE_RAD_S;
        }
    }
    for (unsigned g = 0; g < GROUPS; g++)
    {
        if (!(valid[group_corner[g][0]] && valid[group_corner[g][1]])) { reached[g] = false; }
        if (!reached[g]) { settle_ms[g] = 0U; }
        else if (!settle_ms[g]) { settle_ms[g] = now; }
    }

    if (!chassis_lift_fault)
    {
        /* 同步升降时两组共用四角极值，统一限制高差和轨迹领先量。 */
        if (goal_mm[FRONT] == goal_mm[REAR] && target_pos_mm[FRONT] == target_pos_mm[REAR])
        {
            lowest[FRONT] = lowest[REAR] = fminf(lowest[FRONT], lowest[REAR]);
            highest[FRONT] = highest[REAR] = fmaxf(highest[FRONT], highest[REAR]);
        }
        bool bad_skew = false, bad_limit = false, bad_track = false;
        for (unsigned g = 0; g < GROUPS; g++)
        {
            if (highest[g] - lowest[g] > LIFT_MAX_SKEW_MM) { bad_skew = true; }
            if (lowest[g] < -LIFT_TOL_MM || highest[g] > LIFT_TRAVEL_MM + LIFT_TOL_MM) { bad_limit = true; }
            if (highest[g] > target_pos_mm[g] + LIFT_MAX_SKEW_MM ||
                lowest[g] < target_pos_mm[g] - LIFT_MAX_SKEW_MM) { bad_track = true; }
        }
        if (!ready) { HoldHere(motor_fault ? MOTOR_FAULT : FEEDBACK_LOST); }
        else if (bad_skew) { HoldHere(SKEW); }
        else if (bad_limit || bad_track) { HoldHere(LIMIT); }
        else if (chassis_lift_state == MOVING)
        {
            bool settled = true;
            for (unsigned g = 0; g < GROUPS; g++)
            {
                if (!reached[g] || now - settle_ms[g] < LIFT_SETTLE_MS) { settled = false; }
            }
            if (now - phase_ms >= LIFT_TIMEOUT_MS) { HoldHere(TIMEOUT); }
            else if (settled) { HoldHere(NO_FAULT); }
            else
            {
                for (unsigned g = 0; g < GROUPS; g++)
                {
                    if (target_pos_mm[g] == goal_mm[g]) { target_speed_mm_s[g] = 0.0f; continue; }
                    const float pos = target_pos_mm[g];
                    const float remaining = fabsf(goal_mm[g] - pos);
                    const float lead = LIFT_START_LEAD_MM;
                    const float room = goal_mm[g] > pos ? lowest[g] + lead - pos : pos - highest[g] + lead;
                    const float speed = fminf(LIFT_SPEED_MM_S, fabsf(target_speed_mm_s[g]) + LIFT_ACCEL_MM_S2 * dt);
                    const float brake = sqrtf(2.0f * LIFT_DECEL_MM_S2 * remaining);
                    const float step = Clamp(fminf(speed, brake) * dt, 0.0f, fmaxf(room, 0.0f));
                    target_pos_mm[g] = step >= remaining ? goal_mm[g] : pos + copysignf(step, goal_mm[g] - pos);
                    target_speed_mm_s[g] = (target_pos_mm[g] - pos) / dt;
                }
                chassis_lift_target_mm = (target_pos_mm[FRONT] + target_pos_mm[REAR]) * 0.5f;
            }
        }
    }

    if (chassis_lift_fault) { ZeroSpeed(); return; }
    for (unsigned i = 0; i < CORNERS; i++)
    {
        const unsigned char g = group_of[i];
        /* 组内速度前馈 + 单角位置误差，等价于组整体跟随与组内调平。 */
        const float gap = target_pos_mm[g] - target_speed_mm_s[g] * dt - chassis_lift_height_mm[i];
        const float trim = Clamp(gap * LIFT_SPEED_KP_S, -LIFT_SPEED_TRIM_MM_S, LIFT_SPEED_TRIM_MM_S);
        float ref = target_speed_mm_s[g] == 0.0f && fabsf(gap) < LIFT_HOLD_BAND_MM ? 0.0f :
                          Clamp(target_speed_mm_s[g] + trim, -LIFT_SPEED_MM_S, LIFT_SPEED_MM_S);
        /* 预留响应距离 v*t，按单角剩余距离限制接近终点的速度。 */
        const float distance = goal_mm[g] - chassis_lift_height_mm[i];
        if (ref * target_speed_mm_s[g] > 0.0f || ref * distance > 0.0f)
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
