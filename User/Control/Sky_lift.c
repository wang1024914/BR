#include "Sky_lift.h"
#include <math.h>
#include <stdint.h>
#include "Lift_config.h"
#include "Pickup_config.h"
#include "dm4340p.h"
#include "main.h"

static Sky_Lift_Status_t s_lift;
static uint32_t s_last_ms, s_phase_ms, s_window_ms, s_settle_ms;
static float s_window_min, s_window_max, s_home_start, s_planned_speed;
static uint32_t s_window_loaded_ms, s_window_samples, s_last_position_stamp, s_no_progress_ms;
static float s_window_start_position;
static float s_filtered_velocity, s_hold_integral;
static bool s_velocity_valid, s_seating;
static uint32_t s_settle_duration_ms;
static float s_move_target_rad;

static float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static void WindowReset(float position, uint32_t now)
{
    s_window_min = s_window_max = s_window_start_position = position;
    s_window_ms = now;
    s_window_loaded_ms = s_window_samples = 0U;
}

static void Fault(Sky_Lift_Error_t error, const DM4340P_Status_t *motor)
{
    s_lift.state = SKY_LIFT_FAULT;
    s_lift.error = error;
    /* 停止追赶运动目标；有新鲜反馈时继续限矩保持最后位置。 */
    s_lift.command_rad = motor->position_rad;
    s_planned_speed = 0.0f;
}

/* 反馈失效时撤销力矩，保留首次故障原因，不自动重启回零。 */
static void StopDrive(Sky_Lift_Error_t error, const DM4340P_Status_t *motor)
{
    if (s_lift.state != SKY_LIFT_FAULT) { Fault(error, motor); }
    s_lift.torque_nm = 0.0f;
    (void)DM4340P_SendTorque(0.0f);
}

void Sky_Lift_Init(void)
{
    s_lift = (Sky_Lift_Status_t){0};
    s_last_ms = s_phase_ms = HAL_GetTick();
    s_settle_ms = s_last_position_stamp = s_no_progress_ms = 0U;
    s_planned_speed = s_home_start = s_move_target_rad = 0.0f;
    s_filtered_velocity = s_hold_integral = 0.0f;
    s_velocity_valid = s_seating = false;
    s_settle_duration_ms = SKY_LIFT_SETTLE_MS;
    WindowReset(0.0f, s_last_ms);
    if (!DM4340P_Init()) { s_lift.state = SKY_LIFT_FAULT; s_lift.error = SKY_LIFT_ERROR_CAN; }
}

void Sky_Lift_GetStatus(Sky_Lift_Status_t *out) { *out = s_lift; }

static bool AtRest(float tolerance_rad)
{
    return fabsf(s_move_target_rad - s_lift.position_rad) <= tolerance_rad &&
           fabsf(s_filtered_velocity) <= SKY_LIFT_SETTLE_SPEED_RAD_S;
}

bool Sky_Lift_MoveBelowTop(float offset_rad)
{
    if (!s_lift.homed ||
        (s_lift.state != SKY_LIFT_DESCENDING &&
         s_lift.state != SKY_LIFT_SETTLING &&
         s_lift.state != SKY_LIFT_HOLDING) ||
        !isfinite(offset_rad) || offset_rad < 0.0f || offset_rad > SKY_LIFT_TOP_TO_LOW_RAD)
    {
        return false;
    }
    const float target_rad = s_lift.top_reference_rad - offset_rad;
    const bool holding = s_lift.state == SKY_LIFT_HOLDING;
    const bool stable = holding && AtRest(SKY_LIFT_LOW_TOL_RAD);
    if (s_move_target_rad == target_rad && (!holding || stable))
    {
        /* 相同目标沿用现有动作或保持，避免重置减速和到位计时。 */
        return true;
    }
    if (holding)
    {
        /* 刚到位时积分尚未完全承担载荷，沿用稳定保持时的支撑力矩。 */
        if (stable) { s_hold_integral = Clamp(s_lift.torque_nm, 0.0f, SKY_LIFT_HOLD_I_LIMIT_NM); }
        s_lift.command_rad = s_lift.position_rad;
        s_planned_speed = 0.0f;
    }
    s_seating = offset_rad == SKY_PLACE_TOP_MARGIN_RAD && target_rad < s_lift.position_rad;
    s_settle_duration_ms = s_seating ? SKY_PLACE_SETTLE_MS : SKY_LIFT_FEEDBACK_SETTLE_MS;
    s_move_target_rad = target_rad;
    s_settle_ms = 0U;
    s_phase_ms = HAL_GetTick();
    WindowReset(s_lift.position_rad, s_phase_ms);
    s_lift.state = SKY_LIFT_DESCENDING;
    return true;
}

void Sky_Lift_Hold(void)
{
    if (s_lift.state == SKY_LIFT_DESCENDING || s_lift.state == SKY_LIFT_SETTLING)
    {
        s_move_target_rad = s_lift.position_rad;
        s_lift.command_rad = s_lift.position_rad;
        s_planned_speed = 0.0f;
        /* 停止追赶运动目标时保留已积累的负载支撑力矩。 */
        s_lift.state = SKY_LIFT_HOLDING;
    }
}

static float HoldTorque(float error, float dt)
{
    if (fabsf(error) <= SKY_LIFT_HOLD_DEADBAND_RAD) { error = 0.0f; }
    const float pd = SKY_LIFT_HOLD_KP_NM_RAD * error - SKY_LIFT_HOLD_KD_NM_RAD_S * s_filtered_velocity;
    if (s_lift.state != SKY_LIFT_FAULT)
    {
        const float candidate = Clamp(s_hold_integral + SKY_LIFT_HOLD_KI_NM_RAD_S * error * dt,
                                      -SKY_LIFT_HOLD_I_LIMIT_NM, SKY_LIFT_HOLD_I_LIMIT_NM);
        const float total = pd + candidate;
        if (fabsf(total) <= SKY_LIFT_TORQUE_LIMIT_NM || error * total < 0.0f) { s_hold_integral = candidate; }
    }
    return pd + s_hold_integral;
}

void Sky_Lift_Update(bool extension_clear)
{
    DM4340P_Update();
    if (HAL_GetTick() - s_last_ms < SKY_LIFT_PERIOD_MS) { return; }
    DM4340P_Status_t motor;
    DM4340P_GetStatus(&motor);
    /* 快照之后再取时钟，避免跨毫秒的 CAN 中断令反馈年龄下溢。 */
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - s_last_ms;
    s_last_ms = now;
    const uint32_t dt_ms = elapsed > 20U ? 20U : elapsed;
    const float dt = (float)dt_ms * 0.001f;
    const float previous_position = s_lift.position_rad;
    s_lift.position_rad = motor.position_rad;
    bool position_fresh = motor.position_valid && now - motor.last_position_ms <= SKY_LIFT_OFFLINE_MS;
    bool feedback_fresh = motor.feedback_valid && now - motor.last_feedback_ms <= SKY_LIFT_OFFLINE_MS;
    if (feedback_fresh)
    {
        if (!s_velocity_valid) { s_filtered_velocity = motor.velocity_rad_s; s_velocity_valid = true; }
        else
        {
            float alpha = dt / (SKY_LIFT_VELOCITY_FILTER_MS * 0.001f + dt);
            s_filtered_velocity += alpha * (motor.velocity_rad_s - s_filtered_velocity);
        }
    }

    if (s_lift.state == SKY_LIFT_WAITING)
    {
        /* 前伸寻端期间只读参数和位置，不计入使能前超时。 */
        if (!extension_clear) { s_phase_ms = now; return; }
        if (motor.parameters_ready && position_fresh)
        {
            s_lift.command_rad = motor.position_rad;
            if (!DM4340P_Enable()) { Fault(SKY_LIFT_ERROR_CAN, &motor); return; }
            s_lift.state = SKY_LIFT_ENABLING;
            s_phase_ms = now;
        }
        else if (now - s_phase_ms > SKY_LIFT_READY_TIMEOUT_MS) { Fault(SKY_LIFT_ERROR_TIMEOUT, &motor); }
        return;
    }

    if (!extension_clear && s_lift.state != SKY_LIFT_FAULT) { Fault(SKY_LIFT_ERROR_EXTENSION, &motor); }
    if (!position_fresh || !motor.parameters_ready)
    {
        StopDrive(SKY_LIFT_ERROR_OFFLINE, &motor);
        return;
    }
    if (feedback_fresh && motor.error > 1U)
    {
        StopDrive(SKY_LIFT_ERROR_DEVICE, &motor);
        return;
    }
    if (s_lift.state == SKY_LIFT_ENABLING)
    {
        if (!DM4340P_SendTorque(0.0f)) { Fault(SKY_LIFT_ERROR_CAN, &motor); return; }
        if (feedback_fresh && motor.error == 1U)
        {
            s_lift.state = SKY_LIFT_HOMING_TOP;
            s_lift.command_rad = motor.position_rad;
            s_home_start = motor.position_rad;
            s_phase_ms = now;
            WindowReset(motor.position_rad, now);
        }
        else if (now - s_phase_ms > SKY_LIFT_ENABLE_TIMEOUT_MS) { Fault(SKY_LIFT_ERROR_ENABLE, &motor); }
        return;
    }
    if (!feedback_fresh || motor.error != 1U)
    {
        StopDrive(SKY_LIFT_ERROR_OFFLINE, &motor);
        return;
    }

    float wanted_speed = 0.0f;
    if (s_lift.state == SKY_LIFT_HOMING_TOP)
    {
        if (now - s_phase_ms > SKY_LIFT_HOME_TIMEOUT_MS) { Fault(SKY_LIFT_ERROR_TIMEOUT, &motor); }
        else if (fabsf(motor.position_rad - s_home_start) > SKY_LIFT_HOME_MAX_RAD) { Fault(SKY_LIFT_ERROR_TRAVEL, &motor); }
        else { wanted_speed = SKY_LIFT_HOME_SPEED_RAD_S; }
    }
    else if (s_lift.state == SKY_LIFT_DESCENDING)
    {
        const float error = s_move_target_rad - motor.position_rad;
        const float previous_error = s_move_target_rad - previous_position;
        /* 连续两帧可能跨过整个接管区。切入稳定控制后仍需通过位置和速度判定。 */
        const bool crossed = error * previous_error < 0.0f &&
                             fmaxf(fabsf(error), fabsf(previous_error)) <= SKY_LIFT_APPROACH_RAD;
        if (now - s_phase_ms > SKY_LIFT_DESCEND_TIMEOUT_MS) { Fault(SKY_LIFT_ERROR_TIMEOUT, &motor); }
        else if (fabsf(error) <= SKY_LIFT_CAPTURE_RAD || crossed)
        {
            /* 只接管一次；此后不会因越出到位容差而重新向上/向下规划速度。 */
            s_lift.state = SKY_LIFT_SETTLING;
            s_lift.command_rad = s_move_target_rad;
            s_planned_speed = 0.0f;
            s_settle_ms = 0U;
            s_phase_ms = now;
        }
        else
        {
            /* 放置和预抬缩短慢行段，末端速度不变。 */
            float slow_zone = SKY_LIFT_APPROACH_RAD;
            if (s_seating) { slow_zone = SKY_PLACE_SLOW_RAD; }
            else if (s_move_target_rad == s_lift.top_reference_rad - SKY_PLACE_APPROACH_RAD ||
                     s_move_target_rad == s_lift.top_reference_rad - SKY_PLACE_TOP_MARGIN_RAD) { slow_zone = SKY_PLACE_RAISE_SLOW_RAD; }
            else if (s_move_target_rad == s_lift.top_reference_rad - SKY_TOWER_LIFT_MARGIN_RAD) { slow_zone = SKY_TOWER_LIFT_SLOW_RAD; }
            const float approach = fmaxf(0.0f, fabsf(error) - slow_zone);
            const float slow = SKY_LIFT_APPROACH_RAD_S;
            const float speed = sqrtf(slow * slow + 2.0f * SKY_LIFT_ACCEL_RAD_S2 * approach);
            wanted_speed = copysignf(fminf(speed, SKY_LIFT_SPEED_RAD_S), error);
        }
    }
    else if (s_lift.state == SKY_LIFT_SETTLING)
    {
        /* 落座看连续的新反馈，不等保持环的速度滤波衰减。 */
        bool stable;
        if (s_seating)
        {
            const float above = motor.position_rad - s_move_target_rad;
            stable = above >= -SKY_LIFT_LOW_TOL_RAD && above <= SKY_PLACE_HIGH_TOL_RAD &&
                     fabsf(motor.velocity_rad_s) <= SKY_LIFT_SETTLE_SPEED_RAD_S &&
                     now - motor.last_position_ms < SKY_PLACE_SETTLE_MS && now - motor.last_feedback_ms < SKY_PLACE_SETTLE_MS;
        }
        else
        {
            const bool final = s_move_target_rad == s_lift.top_reference_rad - SKY_PICKUP_TOP_MARGIN_RAD;
            stable = AtRest(final ? SKY_PICKUP_HEIGHT_TOL_RAD : SKY_LIFT_LOW_TOL_RAD);
        }
        if (stable)
        {
            if (s_settle_ms == 0U) { s_settle_ms = now; }
            if (now - s_settle_ms >= s_settle_duration_ms) { s_lift.state = SKY_LIFT_HOLDING; }
        }
        else { s_settle_ms = 0U; }
        if (now - s_phase_ms > SKY_LIFT_SETTLE_TIMEOUT_MS && s_lift.state == SKY_LIFT_SETTLING)
        {
            Fault(SKY_LIFT_ERROR_TIMEOUT, &motor);
        }
    }

    const bool homing = s_lift.state == SKY_LIFT_HOMING_TOP;
    const bool moving = homing || s_lift.state == SKY_LIFT_DESCENDING;
    const float kp = homing ? SKY_LIFT_HOME_KP_NM_RAD : SKY_LIFT_KP_NM_RAD;
    const float dv = (homing ? SKY_LIFT_HOME_ACCEL_RAD_S2 : SKY_LIFT_ACCEL_RAD_S2) * dt;
    s_planned_speed += Clamp(wanted_speed - s_planned_speed, -dv, dv);
    if (moving)
    {
        float step = s_planned_speed * dt;
        if (s_lift.state == SKY_LIFT_DESCENDING)
        {
            float remaining = s_move_target_rad - s_lift.command_rad;
            if (fabsf(step) > fabsf(remaining)) { step = remaining; }
        }
        s_lift.command_rad += step;
        s_lift.command_rad = Clamp(s_lift.command_rad,
                                  motor.position_rad - SKY_LIFT_MAX_LEAD_RAD,
                                  motor.position_rad + SKY_LIFT_MAX_LEAD_RAD);
    }
    /* 运动中冻结负载补偿，进入保持后才微调积分。 */
    const float support = homing ? 0.0f : s_hold_integral;
    const float error = s_lift.command_rad - motor.position_rad;
    float torque;
    if (moving)
    {
        torque = support + kp * error + SKY_LIFT_KD_NM_RAD_S * (s_planned_speed - motor.velocity_rad_s);
    }
    else
    {
        torque = HoldTorque(error, dt);
    }
    const float torque_limit = homing ? fminf(SKY_LIFT_HOME_TORQUE_LIMIT_NM, SKY_LIFT_TORQUE_LIMIT_NM) :
                                      SKY_LIFT_TORQUE_LIMIT_NM;
    float speed_limit = (homing ? SKY_LIFT_HOME_SPEED_RAD_S : SKY_LIFT_SPEED_RAD_S) *
                        SKY_LIFT_OVERSPEED_RATIO;
    if (motor.velocity_rad_s > speed_limit)
    {
        float brake = -SKY_LIFT_KD_NM_RAD_S * (motor.velocity_rad_s - speed_limit);
        if (torque > brake) { torque = brake; }
    }
    if (motor.velocity_rad_s < -speed_limit)
    {
        float brake = -SKY_LIFT_KD_NM_RAD_S * (motor.velocity_rad_s + speed_limit);
        if (torque < brake) { torque = brake; }
    }
    s_lift.torque_nm = Clamp(torque, -torque_limit, torque_limit);

    if (moving)
    {
        if (motor.position_rad < s_window_min) { s_window_min = motor.position_rad; }
        if (motor.position_rad > s_window_max) { s_window_max = motor.position_rad; }
        /* 堵转时的最大可达推力由增益、领先量和速度共同决定，不一定等于设置的力矩上限。 */
        float available = kp * SKY_LIFT_MAX_LEAD_RAD +
                          SKY_LIFT_KD_NM_RAD_S * fabsf(s_planned_speed);
        /* 扣除支撑力矩，按运动方向剩余的力矩余量判断堵转。 */
        const float direction = (homing || s_move_target_rad > motor.position_rad) ? 1.0f : -1.0f;
        available = Clamp(available, 0.0f, torque_limit - direction * support);
        float threshold = SKY_LIFT_STALL_TORQUE_RATIO * available;
        /* 寻顶用新鲜反馈力矩，正常升降用扣除支撑后的指令力矩。 */
        const bool pushing = homing ?
            now - motor.last_feedback_ms <= SKY_LIFT_HOME_TORQUE_FRESH_MS && motor.torque_nm >= threshold :
            available > 0.001f && direction * (s_lift.torque_nm - support) >= threshold;
        if (pushing) { s_window_loaded_ms += dt_ms; }
        if (motor.last_position_ms != s_last_position_stamp)
        {
            s_last_position_stamp = motor.last_position_ms;
            s_window_samples++;
        }
        const uint32_t window_ms = now - s_window_ms;
        if (window_ms >= SKY_LIFT_STALL_WINDOW_MS)
        {
            bool enough_samples = s_window_samples >= SKY_LIFT_STALL_MIN_SAMPLES;
            bool loaded = (float)s_window_loaded_ms >= SKY_LIFT_STALL_LOADED_RATIO * (float)window_ms;
            bool stalled = enough_samples && loaded &&
                           s_window_max - s_window_min <= SKY_LIFT_STALL_DELTA_RAD;
            if (stalled && homing)
            {
                /* 已在上端启动也允许回零；只建立本次上电坐标，不依赖旧绝对角。 */
                s_lift.top_reference_rad = motor.position_rad;
                s_lift.low_target_rad = motor.position_rad - SKY_LIFT_TOP_TO_LOW_RAD;
                s_move_target_rad = s_lift.low_target_rad;
                s_lift.homed = true;
                s_lift.state = SKY_LIFT_DESCENDING;
                s_lift.command_rad = motor.position_rad;
                s_planned_speed = 0.0f;
                s_settle_duration_ms = SKY_LIFT_SETTLE_MS;
                s_settle_ms = 0U;
                s_phase_ms = now;
                s_lift.torque_nm = 0.0f;
                s_no_progress_ms = 0U;
            }
            else if (stalled)
            {
                Fault(SKY_LIFT_ERROR_DESCENT_BLOCKED, &motor);
                s_lift.torque_nm = 0.0f;
            }
            else if (homing)
            {
                float progress_limit = SKY_LIFT_HOME_SPEED_RAD_S * (float)window_ms * 0.001f * 0.10f;
                if (progress_limit > SKY_LIFT_CONTACT_PROGRESS_RAD) { progress_limit = SKY_LIFT_CONTACT_PROGRESS_RAD; }
                const float progress = fabsf(motor.position_rad - s_window_start_position);
                const bool slow_under_load = loaded &&
                    progress <= SKY_LIFT_HOME_CREEP_RAD_S * (float)window_ms * 0.001f;
                if (enough_samples && (slow_under_load ||
                    (progress <= progress_limit && s_planned_speed >= SKY_LIFT_HOME_SPEED_RAD_S * 0.5f)))
                {
                    s_no_progress_ms += window_ms;
                }
                else { s_no_progress_ms = 0U; }
                if (s_no_progress_ms >= SKY_LIFT_CONTACT_TIMEOUT_MS)
                {
                    /* 不足以确认上端时宁可报错，不能长期维持寻限位推力。 */
                    Fault(SKY_LIFT_ERROR_HOME_UNSTABLE, &motor);
                    s_lift.torque_nm = 0.0f;
                }
            }
            WindowReset(motor.position_rad, now);
        }
    }
    if (!DM4340P_SendTorque(s_lift.torque_nm)) { Fault(SKY_LIFT_ERROR_CAN, &motor); }
}
