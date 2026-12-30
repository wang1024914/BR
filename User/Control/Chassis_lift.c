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
static const float group_speed[GROUPS] = {LIFT_FRONT_SPEED_MM_S, LIFT_REAR_SPEED_MM_S};
static float zero[CORNERS], filtered_velocity[CORNERS];
static uint32_t phase_ms, settle_ms[GROUPS];
static bool lift_sync;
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
    // 同一起点和终点的四角升降共用轨迹，单组下放仍独立规划。
    lift_sync = front_mm == rear_mm && target_pos_mm[FRONT] == target_pos_mm[REAR] &&
                front_mm != target_pos_mm[FRONT];
    for (unsigned g = 0; g < GROUPS; g++)
    {
        goal_mm[g] = mm[g];
        settle_ms[g] = 0U;
    }
    phase_ms = HAL_GetTick();
    return true;
}

bool Chassis_Lift_Move(float mm) { return Chassis_Lift_MoveGroups(mm, mm); }

bool Chassis_Lift_AtGroups(float front_mm, float rear_mm)
{
    const float mm[GROUPS] = {front_mm, rear_mm};
    if (chassis_lift_state == IDLE) { return front_mm == 0.0f && rear_mm == 0.0f; }
    if (chassis_lift_fault || chassis_lift_state != HOLDING) { return false; }
    for (unsigned g = 0; g < GROUPS; g++)
    {
        if (goal_mm[g] != mm[g] || settle_ms[g] == 0U ||
            HAL_GetTick() - settle_ms[g] < LIFT_SETTLE_MS) { return false; }
    }
    return true;
}

bool Chassis_Lift_At(float mm) { return Chassis_Lift_AtGroups(mm, mm); }

bool Chassis_Lift_Fault(void) { return chassis_lift_fault != NO_FAULT; }

void Chassis_Lift_Stop(void)
{
    if (chassis_lift_state == ENABLING) { StopBeforeRise(USER_STOP); }
    else if (chassis_lift_state == MOVING)
    {
        HoldHere(USER_STOP);
        ZeroSpeed();
    }
}

bool Chassis_Lift_ResetStop(void)
{
    if (!chassis_lift_fault) { return Chassis_Lift_At(0.0f); }
    if (chassis_lift_fault != USER_STOP) { return false; }
    if (chassis_lift_state == ABORTED)
    {
        /* 使能未完成，尚未下发非零速度。 */
        chassis_lift_state = IDLE;
        chassis_lift_fault = NO_FAULT;
        return true;
    }
    if (chassis_lift_state != HOLDING) { return false; }

    /* 保留首次使能时的零点。四角反馈不全、未回到底或仍在运动时禁止复位。 */
    for (unsigned i = 0; i < CORNERS; ++i)
    {
        RS02_Feedback_t fb;
        if (!RS02_GetFeedback(i + 1U, &fb) || fb.state != 2U || fb.fault ||
            !fb.mech_valid || HAL_GetTick() - fb.mech_ms > LIFT_FEEDBACK_MS ||
            HAL_GetTick() - fb.last_rx_ms > LIFT_FEEDBACK_MS ||
            !(fabsf(fb.mech_rad - zero[i]) * LIFT_MM_PER_RAD <= LIFT_TOL_MM) ||
            !(fabsf(fb.speed_rad_s) <= LIFT_SETTLE_RAD_S)) { return false; }
    }
    for (unsigned g = 0; g < GROUPS; ++g)
    {
        goal_mm[g] = target_pos_mm[g] = target_speed_mm_s[g] = 0.0f;
        settle_ms[g] = 0U;
    }
    chassis_lift_target_mm = 0.0f;
    chassis_lift_fault = NO_FAULT;
    return true;
}

static float Lift_SpeedLimit(unsigned g)
{
    return lift_sync ? fminf(group_speed[FRONT], group_speed[REAR]) : group_speed[g];
}

// 上升跟随最低角，回落跟随最高角，目标只在允许的领先量内推进。
static void Lift_Plan(unsigned g, float low, float high, float dt)
{
    const float pos = target_pos_mm[g];
    if (pos == goal_mm[g])
    {
        target_speed_mm_s[g] = 0.0f;
        return;
    }

    const float remaining = fabsf(goal_mm[g] - pos);
    const float lead = LIFT_START_LEAD_MM;
    const float room = goal_mm[g] > pos ? low + lead - pos : pos - high + lead;
    const float speed = fminf(Lift_SpeedLimit(g), fabsf(target_speed_mm_s[g]) + LIFT_ACCEL_MM_S2 * dt);
    const float brake = sqrtf(2.0f * LIFT_DECEL_MM_S2 * remaining);
    const float step = Clamp(fminf(speed, brake) * dt, 0.0f, fmaxf(room, 0.0f));
    target_pos_mm[g] = step >= remaining ? goal_mm[g] : pos + copysignf(step, goal_mm[g] - pos);
    target_speed_mm_s[g] = (target_pos_mm[g] - pos) / dt;
}

// 共同升降时保留最近一个判稳窗口，避免到顶微调仍与窗口外的旧高度比较。
static float Lift_Span(unsigned i, float height)
{
    enum { SAMPLES = (LIFT_SETTLE_MS + LIFT_PERIOD_MS - 1) / LIFT_PERIOD_MS + 1 };
    static float history[CORNERS][SAMPLES];
    static unsigned count[CORNERS], next[CORNERS];

    const unsigned g = group_of[i];
    if (!lift_sync)
    {
        settle_min[i] = settle_ms[g] ? fminf(settle_min[i], height) : height;
        settle_max[i] = settle_ms[g] ? fmaxf(settle_max[i], height) : height;
        return settle_max[i] - settle_min[i];
    }

    if (!settle_ms[g])
    {
        count[i] = 0;
        next[i] = 0;
    }
    history[i][next[i]] = height;
    next[i] = (next[i] + 1) % SAMPLES;
    if (count[i] < SAMPLES)
    {
        count[i]++;
    }

    float low = height;
    float high = height;
    for (unsigned n = 0; n < count[i]; n++)
    {
        low = fminf(low, history[i][n]);
        high = fmaxf(high, history[i][n]);
    }
    return high - low;
}

static void Lift_Advance(const float low[GROUPS], const float high[GROUPS],
                         const bool reached[GROUPS], uint32_t now, float dt)
{
    if (now - phase_ms >= LIFT_TIMEOUT_MS)
    {
        HoldHere(TIMEOUT);
        return;
    }

    bool settled = true;
    for (unsigned g = 0; g < GROUPS; g++)
    {
        if (!reached[g] || now - settle_ms[g] < LIFT_SETTLE_MS)
        {
            settled = false;
        }
    }
    if (settled)
    {
        HoldHere(NO_FAULT);
        return;
    }

    if (lift_sync)
    {
        Lift_Plan(FRONT, low[FRONT], high[FRONT], dt);
        target_pos_mm[REAR] = target_pos_mm[FRONT];
        target_speed_mm_s[REAR] = target_speed_mm_s[FRONT];
    }
    else
    {
        for (unsigned g = 0; g < GROUPS; g++)
        {
            Lift_Plan(g, low[g], high[g], dt);
        }
    }
    chassis_lift_target_mm = (target_pos_mm[FRONT] + target_pos_mm[REAR]) * 0.5f;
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
                   angle[i].mech_valid && HAL_GetTick() - angle[i].mech_ms <= LIFT_FEEDBACK_MS;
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
        reached[g] = ready && target_pos_mm[g] == goal_mm[g];
    }
    for (unsigned i = 0; i < CORNERS; i++)
    {
        if (!valid[i]) { continue; }
        const unsigned char g = group_of[i];
        const float height = direction[i] * (angle[i].mech_rad - zero[i]) * LIFT_MM_PER_RAD;
        chassis_lift_height_mm[i] = height;
        chassis_lift_torque_nm[i] = angle[i].torque_nm;
        const float speed = direction[i] * angle[i].speed_rad_s;
        filtered_velocity[i] += LIFT_SPEED_ALPHA * (speed - filtered_velocity[i]);
        lowest[g] = fminf(lowest[g], height);
        highest[g] = fmaxf(highest[g], height);
        if (reached[g])
        {
            /* 按计圈角的实际位移判稳，避免瞬时测速噪声反复清零计时。 */
            const float span = Lift_Span(i, height);
            reached[g] = fabsf(height - goal_mm[g]) <= LIFT_TOL_MM &&
                         span <= LIFT_SETTLE_SPAN_MM &&
                         fabsf(filtered_velocity[i]) <= LIFT_SETTLE_RAD_S;
        }
    }
    for (unsigned g = 0; g < GROUPS; g++)
    {
        if (!(valid[group_corner[g][0]] && valid[group_corner[g][1]])) { reached[g] = false; }
        if (!reached[g]) { settle_ms[g] = 0U; }
        else if (!settle_ms[g]) { settle_ms[g] = now; }
    }

    if (lift_sync && chassis_lift_state == MOVING)
    {
        // 用前组存放四角公共轨迹，检查高差和跟随误差也使用四角的实际极值。
        lowest[FRONT] = fminf(lowest[FRONT], lowest[REAR]);
        highest[FRONT] = fmaxf(highest[FRONT], highest[REAR]);
    }

    if (!chassis_lift_fault)
    {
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
            Lift_Advance(lowest, highest, reached, now, dt);
        }
    }

    if (chassis_lift_fault) { ZeroSpeed(); return; }
    for (unsigned i = 0; i < CORNERS; i++)
    {
        const unsigned char g = group_of[i];
        /* 组内速度前馈 + 单角位置误差，等价于组整体跟随与组内调平。 */
        const float gap = target_pos_mm[g] - target_speed_mm_s[g] * dt - chassis_lift_height_mm[i];
        const float trim = Clamp(gap * LIFT_SPEED_KP_S, -LIFT_SPEED_TRIM_MM_S, LIFT_SPEED_TRIM_MM_S);
        const float limit = Lift_SpeedLimit(g);
        float ref = target_speed_mm_s[g] == 0.0f && fabsf(gap) < LIFT_HOLD_BAND_MM ? 0.0f :
                          Clamp(target_speed_mm_s[g] + trim, -limit, limit);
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
        if (RS02_SetSpeed(i + 1U, direction[i] * chassis_lift_speed_mm_s[i] / LIFT_MM_PER_RAD) != BSP_CAN_OK)
        {
            HoldHere(CAN_ERROR);
            ZeroSpeed();
            return;
        }
    }
}
