#include "Sky_gripper.h"
#include "Sky_extension.h"
#include "Sky_lift.h"
#include "Sky_pickup.h"
#include "climb.h"
#include "climb_config.h"

#include <math.h>
#include <stddef.h>

#include "Gripper_config.h"
#include "Pickup_config.h"
#include "Lift_config.h"
#include "Motor_config.h"
#include "main.h"
#include "remote_revice.h"

#define SKY_PI      3.14159265358979323846f
#define SKY_TWO_PI  (2.0f * SKY_PI)

/*============================== 通用小工具 ==============================*/
static float clampf(float value, float min_value, float max_value)
{
    return value > max_value ? max_value : (value < min_value ? min_value : value);
}

/* 首帧前可预设目标；曾经在线后掉线则拒绝使能。 */
static int Sky_MotorEnable(uint8_t esc_id, const M2006_State_t *state, bool require_feedback)
{
    if (state->has_feedback ? !state->online : require_feedback)
    {
        return M2006_ERR_NO_FEEDBACK;
    }
    return state->enabled ? M2006_OK : M2006_SetEnabled(esc_id, true);
}

static int Sky_MotorPrepare(uint8_t esc_id, M2006_State_t *state, bool require_feedback)
{
    int rc = M2006_GetState(esc_id, state);
    return rc == M2006_OK ? Sky_MotorEnable(esc_id, state, require_feedback) : rc;
}

/*============================== ID1 角度关节 ==============================*/
static int PrepareAngle(bool require_feedback)
{
    M2006_State_t state;
    return Sky_MotorPrepare(SKY_ANGLE_ESC_ID, &state, require_feedback);
}

int Sky_Angle_SetAngleRad(float angle_rad)
{
    if (!isfinite(angle_rad)) { return M2006_ERR_PARAM; }
    const int rc = PrepareAngle(false);
    if (rc != M2006_OK) { return rc; }
    return M2006_SetAngleRad(SKY_ANGLE_ESC_ID, angle_rad);
}

/* 首次使能时驱动跟随当前位置，之后从上一连续目标累加。 */
int Sky_Angle_RotateDeltaRad(float delta_rad)
{
    if (!isfinite(delta_rad)) { return M2006_ERR_PARAM; }
    const int rc = PrepareAngle(true);
    if (rc != M2006_OK) { return rc; }
    return M2006_AddAngleRad(SKY_ANGLE_ESC_ID, delta_rad);
}

static int Sky_Angle_Flip(int32_t steps)
{
    const int rc = PrepareAngle(true);
    if (rc != M2006_OK) { return rc; }
    return M2006_AddAngleCounts(SKY_ANGLE_ESC_ID, steps * SKY_FLIP_90_COUNTS);
}

int Sky_Angle_RotatePositive90(void) { return Sky_Angle_Flip(1); }
int Sky_Angle_RotateNegative90(void) { return Sky_Angle_Flip(-1); }
int Sky_Angle_Rotate180(void) { return Sky_Angle_Flip(2); }
int Sky_Angle_SetZero(void) { return M2006_SetZero(SKY_ANGLE_ESC_ID); }

/*============================== ID2 夹爪状态 ==============================*/
static bool s_started, s_controls_ready;
static bool s_homed;
static bool s_contact, s_grip_requested, s_hold_lost;
static Sky_Gripper_State_e s_state;
static float s_target_closure_mm;
static float s_home_start_rev;
static uint32_t s_state_since_ms;
static uint32_t s_last_update_ms;
static uint32_t s_stall_ms;
static float s_current_sum;
static volatile float s_contact_avg_a;    // 保留最近一次夹持判定的平均电流，供 SWD 读取

/*============================== DM4310 夹爪轴旋转 ==============================*/
static bool s_position_initialized;
static bool s_target_set;
static bool s_wrist_startup_motion;
static float s_target_motor_rad;
static float s_command_motor_rad;
static float s_level_torque_nm;
static float s_wrist_mit_offset_rad;
static uint32_t s_wrist_last_update_ms;

static float axis_to_motor_rad(float axis_rad)
{
    return axis_rad * SKY_WRIST_GEAR_DIRECTION *
           SKY_WRIST_GEAR_OUTPUT_TEETH / SKY_WRIST_GEAR_MOTOR_TEETH;
}

static void Sky_Wrist_Init(void)
{
    DM4310_V12_Init();
    s_position_initialized = false;
    s_target_set = true;
    s_wrist_startup_motion = true;
    s_target_motor_rad = clampf(SKY_WRIST_STARTUP_RAD,
                                SKY_WRIST_MOTOR_MIN_RAD,
                                SKY_WRIST_MOTOR_MAX_RAD);
    s_command_motor_rad = 0.0f;
    s_wrist_mit_offset_rad = 0.0f;
    s_wrist_last_update_ms = HAL_GetTick();
}

int Sky_Wrist_SetAngleRad(float angle_rad)
{
    if (!isfinite(angle_rad)) { return DM4310_V12_ERR_PARAM; }
    return Sky_Wrist_SetMotorAngleRad(clampf(axis_to_motor_rad(angle_rad),
                                           SKY_WRIST_MOTOR_MIN_RAD,
                                           SKY_WRIST_MOTOR_MAX_RAD));
}

static int Sky_Wrist_Read(DM4310_V12_Status_t *state)
{
    int rc = DM4310_V12_GetStatus(state);
    if (rc != DM4310_V12_OK) { return rc; }
    if (!state->online || !state->position_valid || !state->output_position_valid)
    {
        return DM4310_V12_ERR_OFFLINE;
    }
    if (!state->parameters_ready) { return DM4310_V12_ERR_NOT_READY; }
    return state->error_code > 1U ? DM4310_V12_ERR_FAULT : DM4310_V12_OK;
}

int Sky_Wrist_SetMotorAngleRad(float angle_rad)
{
    DM4310_V12_Status_t state;
    if (!isfinite(angle_rad)) { return DM4310_V12_ERR_PARAM; }

    int rc = Sky_Wrist_Read(&state);
    if (rc != DM4310_V12_OK) { return rc; }
    if (angle_rad < SKY_WRIST_MOTOR_MIN_RAD || angle_rad > SKY_WRIST_MOTOR_MAX_RAD)
    {
        return DM4310_V12_ERR_PARAM;
    }

    if (angle_rad != s_target_motor_rad) { s_level_torque_nm = 0.0f; }
    s_target_motor_rad = angle_rad;
    s_target_set = true;
    s_wrist_startup_motion = false;
    return DM4310_V12_OK;
}

int Sky_Wrist_Disable(void)
{
    s_target_set = false;
    s_wrist_startup_motion = false;
    s_position_initialized = false;
    return DM4310_V12_Disable();
}

float Sky_Wrist_CommandRad(void)
{
    return s_command_motor_rad;
}

void Sky_Wrist_Update(void)
{
    DM4310_V12_Status_t state;
    if (!s_target_set || Sky_Wrist_Read(&state) != DM4310_V12_OK)
    {
        /* 反馈恢复后从实测位置重新规划，避免沿用失联前的斜坡位置。 */
        s_position_initialized = false;
        s_level_torque_nm = 0.0f;
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (!s_position_initialized)
    {
        /* 标定限位使用 0x51 输出轴绝对角；MIT 命令使用 0x50/反馈控制坐标。 */
        s_wrist_mit_offset_rad = state.motor_position_rad - state.output_position_rad;
        s_command_motor_rad = state.output_position_rad;
        s_wrist_last_update_ms = now;
        s_position_initialized = true;
    }

    uint32_t dt_ms = now - s_wrist_last_update_ms;
    if (dt_ms > 20U) { dt_ms = 20U; }
    s_wrist_last_update_ms = now;

    float speed_rad_s = s_wrist_startup_motion ? SKY_WRIST_STARTUP_SPEED_RAD_S : SKY_WRIST_SPEED_LIMIT_RAD_S;
    const float error_rad = s_target_motor_rad - s_command_motor_rad;
    const bool level_target = s_target_motor_rad == SKY_PICKUP_WRIST_LEVEL_RAD;
    const bool loaded_level = level_target && s_state == SKY_GRIPPER_GRIPPING && s_contact;
    if (s_state == SKY_GRIPPER_OPEN && s_target_motor_rad == SKY_WRIST_STARTUP_RAD && error_rad > SKY_PICKUP_TILT_SLOW_RAD)
    {
        speed_rad_s = SKY_WRIST_STARTUP_SPEED_RAD_S;
    }
    else if (s_state == SKY_GRIPPER_OPEN &&
        (s_target_motor_rad == SKY_PICKUP_WRIST_GRAB_RAD || s_target_motor_rad == SKY_PLACE_WRIST_RAD) &&
        error_rad < -SKY_PICKUP_TILT_SLOW_RAD)
    {
        speed_rad_s = s_target_motor_rad == SKY_PLACE_WRIST_RAD ?
                      SKY_TOWER_LOWER_SPEED_RAD_S : SKY_PICKUP_TILT_SPEED_RAD_S;
    }
    else if (loaded_level || s_target_motor_rad == SKY_TOWER_WRIST_RAD)
    {
        speed_rad_s = SKY_PICKUP_LEVEL_SPEED_RAD_S;
    }
    const float dt = (float)dt_ms * 0.001f;
    float step_rad = speed_rad_s * dt;
    bool lead_limited = false;
    if (level_target && error_rad > 0.0f)
    {
        /* 到达停机门槛前先连续降速，避免速度指令突然归零。 */
        const float remaining_lead = SKY_PICKUP_LEVEL_LEAD_RAD -
                                     (s_command_motor_rad - state.output_position_rad);
        const float scale = clampf(remaining_lead / SKY_PICKUP_LEVEL_SLOW_BAND_RAD, 0.0f, 1.0f);
        lead_limited = scale < 1.0f;
        step_rad = fminf(step_rad * scale, fmaxf(remaining_lead, 0.0f));
        speed_rad_s = dt > 0.0f ? step_rad / dt : 0.0f;
    }
    float velocity_rad_s = 0.0f;
    if (fabsf(error_rad) <= step_rad) { s_command_motor_rad = s_target_motor_rad; }
    else
    {
        s_command_motor_rad += copysignf(step_rad, error_rad);
        velocity_rad_s = copysignf(speed_rad_s, error_rad);
    }

    /* 反馈限速时即可补偿负载，避免腕部追不上而斜坡一直无法完成。 */
    const float tracking_error = s_command_motor_rad - state.output_position_rad;
    if (!loaded_level || fabsf(tracking_error) >= SKY_PICKUP_DRIFT_RAD ||
        now - state.output_position_tick > DM4310_V12_OFFLINE_TIMEOUT_MS)
    {
        s_level_torque_nm = 0.0f;
    }
    else if (lead_limited || velocity_rad_s == 0.0f)
    {
        s_level_torque_nm = clampf(s_level_torque_nm + SKY_PICKUP_LEVEL_KI * tracking_error * dt,
                                   -SKY_PICKUP_LEVEL_LIMIT_NM, SKY_PICKUP_LEVEL_LIMIT_NM);
    }

    (void)DM4310_V12_SetMitCommand(s_command_motor_rad + s_wrist_mit_offset_rad,
                                    velocity_rad_s,
                                    SKY_WRIST_MIT_KP,
                                    SKY_WRIST_MIT_KD,
                                    SKY_WRIST_TORQUE_FF_NM + s_level_torque_nm);
}

/*============================== ID2 夹爪控制 ==============================*/
static void enter_state(Sky_Gripper_State_e state, uint32_t now)
{
    if (state == SKY_GRIPPER_CLOSING) { s_contact_avg_a = 0.0f; }
    s_state = state;
    s_state_since_ms = now;
    s_stall_ms = 0U;
    s_current_sum = 0.0f;
    s_contact = false;
    s_hold_lost = false;
    s_grip_requested = false;
}

static void enter_fault(void)
{
    (void)Sky_Gripper_Stop();
    s_state = SKY_GRIPPER_FAULT;
}

static bool can_position(void)
{
    return s_homed && s_state != SKY_GRIPPER_FAULT;
}

/* 回零与夹紧互斥，切换状态时清除累计时间。 */
static bool home_stalled(const M2006_State_t *state, uint32_t dt)
{
    const bool blocked = fabsf(state->current_a) > SKY_GRIPPER_HOME_STALL_CURRENT_A &&
                         fabsf(state->speed_rad_s) < SKY_GRIPPER_HOME_STALL_SPEED_RAD_S;
    s_stall_ms = blocked ? s_stall_ms + dt : 0U;
    return s_stall_ms >= SKY_GRIPPER_HOME_STALL_MS;
}

static const float closure_deadband_mm = M2006_GRIPPER_POSITION_DEADBAND_REV * M2006_GRIPPER_CLOSURE_MM_PER_REV;

static bool at_target(const M2006_State_t *state, float target_mm)
{
    const float target_rev = target_mm / M2006_GRIPPER_CLOSURE_MM_PER_REV;
    const float error_mm = (state->position_rev - target_rev) * M2006_GRIPPER_CLOSURE_MM_PER_REV;
    return fabsf(error_mm) <= closure_deadband_mm;
}

/* 只复核曾经夹紧的 ID2，不能把空夹或机械卡滞认作一次新的夹取。 */
static bool hold_stable(const M2006_State_t *motor)
{
    return motor->online && motor->enabled && motor->mode == M2006_MODE_POSITION &&
           at_target(motor, s_target_closure_mm) &&
           motor->position_rev * M2006_GRIPPER_CLOSURE_MM_PER_REV > SKY_GRIPPER_STALL_MIN_CLOSURE_MM &&
           fabsf(motor->speed_rad_s) < SKY_GRIPPER_STALL_SPEED_RAD_S &&
           motor->current_a > SKY_GRIPPER_HOLD_CURRENT_A;
}

/* 闭合和保持共用低速窗口。只计闭合方向的净电流，避免把反向制动当成夹紧。 */
static void update_contact(const M2006_State_t *state, uint32_t now, uint32_t dt)
{
    const bool slow = fabsf(state->speed_rad_s) < SKY_GRIPPER_STALL_SPEED_RAD_S;
    if (!slow && s_state == SKY_GRIPPER_CLOSING)
    {
        s_stall_ms = 0U;
        s_current_sum = 0.0f;
        return;
    }
    s_stall_ms += dt;
    if (slow) { s_current_sum += state->current_a * dt; }
    if (s_stall_ms < (s_contact ? SKY_GRIPPER_HOLD_WINDOW_MS : SKY_GRIPPER_STALL_MS)) { return; }

    s_contact_avg_a = s_current_sum / s_stall_ms;
    const bool reached = at_target(state, s_target_closure_mm);
    const float threshold = s_contact && reached ? SKY_GRIPPER_HOLD_CURRENT_A : SKY_GRIPPER_STALL_CURRENT_A;
    const bool loaded = s_contact_avg_a > threshold;
    const float closure = state->position_rev * M2006_GRIPPER_CLOSURE_MM_PER_REV;
    const bool closed = closure > SKY_GRIPPER_STALL_MIN_CLOSURE_MM;
    s_stall_ms = 0U;
    s_current_sum = 0.0f;
    if (s_contact)
    {
        s_contact = loaded && closed;
        s_hold_lost = !s_contact;
        return;
    }
    if (loaded && !closed) { enter_fault(); return; }
    if (!loaded && !reached) { return; }

    /* 只在夹取确认时预置一次，空夹和普通定位不加力。 */
    if (loaded && s_grip_requested)
    {
        const float preload = fmaxf(SKY_GRIPPER_HOLD_PRELOAD_A, s_contact_avg_a);
        if (M2006_HoldPosition(SKY_GRIPPER_ESC_ID, preload) != M2006_OK) { enter_fault(); return; }
        s_target_closure_mm = closure;
    }
    enter_state(SKY_GRIPPER_GRIPPING, now);
    s_contact = loaded;
}

static Sky_Gripper_State_e settled_state(float target_closure_mm)
{
    const float open_limit = SKY_GRIPPER_OPEN_CLOSURE_MM + closure_deadband_mm;
    return (target_closure_mm <= open_limit) ? SKY_GRIPPER_OPEN : SKY_GRIPPER_GRIPPING;
}

/* 调用前已确认 ID2 可用，只有目标写入成功才切换状态。 */
static int set_position_closure(float closure_mm, Sky_Gripper_State_e state)
{
    const float target = clampf(closure_mm, 0.0f, M2006_GRIPPER_MAX_CLOSURE_MM);
    float scale = 1.0f;
    if (state == SKY_GRIPPER_CLOSING)
    {
        Sky_Pickup_Status_t pickup;
        Sky_Pickup_GetStatus(&pickup);
        scale = pickup.state == SKY_TOWER_GRAB ? SKY_TOWER_CLOSE_SPEED_SCALE : SKY_GRIPPER_CLOSE_SPEED_SCALE;
    }
    else if (state == SKY_GRIPPER_OPENING && Sky_Pickup_IsActive()) { scale = SKY_PLACE_OPEN_SPEED_SCALE; }
    int rc = M2006_SetPositionRevScaled(SKY_GRIPPER_ESC_ID, target / M2006_GRIPPER_CLOSURE_MM_PER_REV, scale);
    if (rc == M2006_OK)
    {
        s_target_closure_mm = target;
        enter_state(state, HAL_GetTick());
    }
    return rc;
}

static int move_gripper(float closure_mm, Sky_Gripper_State_e state)
{
    M2006_State_t motor;
    if (!can_position()) { return M2006_ERR_STATE; }
    if (!isfinite(closure_mm)) { return M2006_ERR_PARAM; }

    int rc = Sky_MotorPrepare(SKY_GRIPPER_ESC_ID, &motor, false);
    if (rc != M2006_OK) { return rc; }
    return set_position_closure(closure_mm, state);
}

void Sky_Gripper_Init(void)
{
    Sky_Extension_Init();
    Sky_Wrist_Init();
    Sky_Lift_Init();
    Sky_Pickup_Init();
    s_started = s_controls_ready = false;
    s_homed = false;
    s_target_closure_mm = 0.0f;
    s_last_update_ms = HAL_GetTick();
    enter_state(SKY_GRIPPER_DISABLED, s_last_update_ms);
    s_home_start_rev = 0.0f;
}

static void Sky_Gripper_UpdateStateMachine(void)
{
    const uint32_t now = HAL_GetTick();
    uint32_t dt = now - s_last_update_ms;
    s_last_update_ms = now;
    if (dt > 100U) { dt = 100U; }
    if (s_state == SKY_GRIPPER_DISABLED || s_state == SKY_GRIPPER_FAULT) { return; }

    M2006_State_t state;
    if (M2006_GetState(SKY_GRIPPER_ESC_ID, &state) != M2006_OK) { return; }
    if (!state.enabled) { enter_state(SKY_GRIPPER_DISABLED, now); return; }
    if (!state.has_feedback) { return; }
    if (!state.online) { enter_fault(); return; }

#if SKY_GRIPPER_AUTO_HOME_ON_START
    if (!s_homed && s_state == SKY_GRIPPER_IDLE)
    {
        (void)Sky_Gripper_Home();
        return;
    }
#endif

    const uint32_t elapsed = now - s_state_since_ms;
    switch (s_state)
    {
    case SKY_GRIPPER_HOMING:
        /* 张开方向为负，位置反向增大时停止回零。 */
        if (state.mode != M2006_MODE_SPEED ||
            state.position_rev > s_home_start_rev + SKY_GRIPPER_HOME_WRONG_DIR_REV)
        {
            enter_fault();
        }
        else if (home_stalled(&state, dt))
        {
            if (M2006_SetEnabled(SKY_GRIPPER_ESC_ID, false) != M2006_OK ||
                M2006_SetZero(SKY_GRIPPER_ESC_ID) != M2006_OK ||
                M2006_SetEnabled(SKY_GRIPPER_ESC_ID, true) != M2006_OK ||
                set_position_closure(SKY_GRIPPER_OPEN_CLOSURE_MM, SKY_GRIPPER_OPENING) != M2006_OK)
            {
                enter_fault();
                break;
            }
            s_homed = true;
        }
        else if (elapsed > SKY_GRIPPER_HOME_TIMEOUT_MS)
        {
            enter_fault();
        }
        break;

    case SKY_GRIPPER_OPENING:
    case SKY_GRIPPER_CLOSING:
        if (state.mode != M2006_MODE_POSITION) { enter_fault(); break; }
        if (s_state == SKY_GRIPPER_OPENING && at_target(&state, s_target_closure_mm))
        {
            enter_state(settled_state(s_target_closure_mm), now);
        }
        else if (elapsed > SKY_GRIPPER_MOVE_TIMEOUT_MS) { enter_fault(); }
        else if (s_state == SKY_GRIPPER_CLOSING)
        {
            update_contact(&state, now, dt);
        }
        break;

    case SKY_GRIPPER_GRIPPING:
        if (state.mode != M2006_MODE_POSITION) { s_contact = s_hold_lost = false; }
        else if (s_contact) { update_contact(&state, now, dt); }
        else if (s_hold_lost)
        {
            if (!hold_stable(&state)) { s_stall_ms = 0U; }
            else if (s_stall_ms < SKY_GRIPPER_STALL_MS) { s_stall_ms += dt; }
        }
        break;

    default:
        break;
    }
}

int Sky_Gripper_Home(void)
{
    M2006_State_t state;
    if (s_state == SKY_GRIPPER_HOMING) { return M2006_OK; }

    int rc = Sky_MotorPrepare(SKY_GRIPPER_ESC_ID, &state, true);
    if (rc != M2006_OK) { return rc; }

    rc = M2006_SetSpeedRadS(SKY_GRIPPER_ESC_ID, -SKY_GRIPPER_HOME_SPEED_RAD_S);
    if (rc != M2006_OK) { return rc; }

    s_homed = false;
    enter_state(SKY_GRIPPER_HOMING, HAL_GetTick());
    s_home_start_rev = state.position_rev;
    return M2006_OK;
}

int Sky_Gripper_SetZero(void)
{
    M2006_State_t motor_state;
    if (s_state == SKY_GRIPPER_HOMING) { return M2006_ERR_STATE; }
    if (M2006_GetState(SKY_GRIPPER_ESC_ID, &motor_state) != M2006_OK || !motor_state.online)
    {
        return M2006_ERR_NO_FEEDBACK;
    }
    const int rc = M2006_SetZero(SKY_GRIPPER_ESC_ID);
    if (rc != M2006_OK) { return rc; }

    s_homed = true;
    s_target_closure_mm = 0.0f;
    enter_state(SKY_GRIPPER_OPEN, HAL_GetTick());
    return M2006_OK;
}

int Sky_Gripper_Open(void)
{
    return move_gripper(SKY_GRIPPER_OPEN_CLOSURE_MM, SKY_GRIPPER_OPENING);
}

int Sky_Gripper_Close(void)
{
    const int rc = move_gripper(SKY_GRIPPER_GRIP_CLOSURE_MM, SKY_GRIPPER_CLOSING);
    if (rc == M2006_OK) { s_grip_requested = true; }
    return rc;
}

int Sky_Gripper_SetGapMm(float gap_mm)
{
    if (!isfinite(gap_mm)) { return M2006_ERR_PARAM; }
    const float gap = clampf(gap_mm, M2006_GRIPPER_SOFT_MIN_GAP_MM,
                             M2006_GRIPPER_OPEN_GAP_MM);
    return Sky_Gripper_SetClosureMm(M2006_GRIPPER_OPEN_GAP_MM - gap);
}

/* 绝对、相对定位共用一次状态快照，方向和目标都按同一帧计算。 */
static int position_closure(float mm, bool relative)
{
    if (!isfinite(mm)) { return M2006_ERR_PARAM; }
    if (!can_position()) { return M2006_ERR_STATE; }

    M2006_State_t motor;
    if (M2006_GetState(SKY_GRIPPER_ESC_ID, &motor) != M2006_OK) { return M2006_ERR_STATE; }
    const float current = motor.position_rev * M2006_GRIPPER_CLOSURE_MM_PER_REV;
    if (relative)
    {
        mm += motor.mode == M2006_MODE_POSITION ?
              motor.target * M2006_GRIPPER_CLOSURE_MM_PER_REV : current;
        if (!isfinite(mm)) { return M2006_ERR_PARAM; }
    }
    const float target = clampf(mm, 0.0f, M2006_GRIPPER_MAX_CLOSURE_MM);
    Sky_Gripper_State_e next = fabsf(target - current) <= closure_deadband_mm ? settled_state(target) :
                               (target > current ? SKY_GRIPPER_CLOSING : SKY_GRIPPER_OPENING);
    int rc = Sky_MotorEnable(SKY_GRIPPER_ESC_ID, &motor, false);
    return rc == M2006_OK ? set_position_closure(target, next) : rc;
}

int Sky_Gripper_SetClosureMm(float closure_mm)
{
    return position_closure(closure_mm, false);
}

int Sky_Gripper_MoveClosureMm(float delta_mm)
{
    return position_closure(delta_mm, true);
}

int Sky_Gripper_Hold(void)
{
    M2006_State_t state;
    if (!can_position()) { return M2006_ERR_STATE; }

    int rc = Sky_MotorPrepare(SKY_GRIPPER_ESC_ID, &state, true);
    if (rc != M2006_OK) { return rc; }

    return set_position_closure(state.position_rev * M2006_GRIPPER_CLOSURE_MM_PER_REV,
                                SKY_GRIPPER_GRIPPING);
}

int Sky_Gripper_Stop(void)
{
    int rc = M2006_SetEnabled(SKY_GRIPPER_ESC_ID, false);
    enter_state(SKY_GRIPPER_DISABLED, HAL_GetTick());
    return rc;
}

int Sky_Gripper_GetStatus(Sky_Gripper_Status_t *out)
{
    if (out == NULL) { return M2006_ERR_PARAM; }
    M2006_State_t state;
    const int rc = M2006_GetState(SKY_GRIPPER_ESC_ID, &state);
    *out = (Sky_Gripper_Status_t){.state = s_state};
    if (rc != M2006_OK) { return rc; }

    const float closure = state.position_rev * M2006_GRIPPER_CLOSURE_MM_PER_REV;
    const float target_closure =
        (state.mode == M2006_MODE_POSITION)
            ? (state.target * M2006_GRIPPER_CLOSURE_MM_PER_REV)
            : s_target_closure_mm;

    out->contact = s_contact && s_state == SKY_GRIPPER_GRIPPING;
    out->window_current_a = s_contact_avg_a;
    out->homed = s_homed;
    out->online = state.online;
    out->enabled = state.enabled;
    out->at_target = (state.mode == M2006_MODE_POSITION) &&
                     at_target(&state, target_closure);
    out->gap_mm = M2006_GRIPPER_OPEN_GAP_MM - closure;
    out->closure_mm = closure;
    out->target_gap_mm = M2006_GRIPPER_OPEN_GAP_MM - target_closure;
    out->target_closure_mm = target_closure;
    out->current_a = state.current_a;
    out->speed_mm_s = state.speed_rad_s * M2006_GRIPPER_CLOSURE_MM_PER_REV / SKY_TWO_PI;
    if (s_state == SKY_GRIPPER_GRIPPING)
    {
        out->hold_time_ms = HAL_GetTick() - s_state_since_ms;
        out->hold_time_warn = out->hold_time_ms >= SKY_GRIPPER_HOLD_WARN_MS;
    }
    return M2006_OK;
}

bool Sky_Gripper_IsHomed(void) { return s_homed; }

/*============================== ELRS 遥控 ==============================*/
typedef struct
{
    int16_t mode_gear;
    int16_t action_gear;
    bool start_pressed;
    bool stop_pressed;
    bool forward;
    bool backward;
    uint32_t frame_count;
    uint32_t last_frame_ms;
} Sky_RcSnapshot_t;

typedef struct
{
    int16_t e, f;
    Sky_Pickup_State_t step;
    Sky_Gripper_State_e grip;
    bool contact;
} Sky_RcPress_t;

volatile uint32_t sky_rc_presses, sky_rc_starts;
static volatile Sky_RcPress_t sky_rc_last_press;
static uint32_t s_rc_frame_count;
static bool s_rc_online;
static bool s_rc_baseline_valid;
static bool s_rc_forward;
static bool s_rc_backward;

/* 原子读取帧信息，避免中断更新时数据来自不同帧。 */
static void Sky_Rc_Snapshot(Sky_RcSnapshot_t *out)
{
    /* DMA1 Stream0 优先级为 0，FreeRTOS 临界区无法屏蔽它。 */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();

    out->mode_gear = Elrs.E;
    out->action_gear = Elrs.F;
    out->start_pressed = Elrs_CPressed != 0U;
    Elrs_CPressed = 0U;
    out->stop_pressed = Elrs.D != 0;
    out->forward = Elrs.A != 0;
    out->backward = Elrs.B != 0;
    out->frame_count = Elrs_FrameCount;
    out->last_frame_ms = Elrs_LastFrameMs;

    __set_PRIMASK(mask);
}

/* 遥控失联：取消拾取，清除 ID1 旧目标，释放腕部和 ID2。 */
static void Sky_EmergencyStop(void)
{
    Sky_Pickup_Cancel();
    (void)M2006_SetEnabled(SKY_ANGLE_ESC_ID, false);
    (void)Sky_Gripper_Stop();
    (void)Sky_Wrist_Disable();
}

/* 先按的键决定方向，另一键随后按下时沿同一方向再走 90°。 */
static void Sky_Rc_Flip(const Sky_RcSnapshot_t *rc)
{
    const bool press_a = rc->forward && !s_rc_forward;
    const bool press_b = rc->backward && !s_rc_backward;
    s_rc_forward = rc->forward;
    s_rc_backward = rc->backward;

    /* 禁用期间也更新按键基准，退出五色石模式不会补触发。 */
    if (!s_rc_baseline_valid || (rc->mode_gear == SKY_RC_HIGH_GEAR && rc->action_gear == SKY_RC_HIGH_GEAR))
    {
        return;
    }
    if (press_a == press_b) { return; }  // 无新按键或同帧按下，无法判定先后

    const bool forward = press_a ? !rc->backward : rc->forward;
    (void)Sky_Angle_Flip(forward ? SKY_RC_FLIP_FORWARD_SIGN : -SKY_RC_FLIP_FORWARD_SIGN);
}

/* 失联先停机，按键在本轮反馈更新后分发。 */
static void Sky_Rc_CheckLink(Sky_RcSnapshot_t rc)
{
    if (rc.frame_count == 0U) { return; }

    const uint32_t now = HAL_GetTick();
    if (rc.frame_count != s_rc_frame_count)
    {
        s_rc_frame_count = rc.frame_count;
        s_rc_online = true;
    }

    if ((uint32_t)(now - rc.last_frame_ms) > SKY_RC_FRAME_TIMEOUT_MS)
    {
        if (s_rc_online)
        {
            s_rc_online = false;
            s_rc_baseline_valid = false;
            Climb_Stop();
            if (s_started) { Sky_EmergencyStop(); }
        }
    }
}

static void Sky_Rc_Process(Sky_RcSnapshot_t rc)
{
    static bool last_stop;
    if (!s_rc_online) { return; }
    const bool stop = rc.stop_pressed && !last_stop;
    last_stop = rc.stop_pressed;
    if (stop && s_rc_baseline_valid)
    {
        if (Climb_GetStage() == CLIMB_FAULT) { Climb_Init(); }
        else { Climb_Stop(); }
        return;
    }
    if (!s_controls_ready) { return; }
    Sky_Rc_Flip(&rc);
    if (!s_rc_baseline_valid)
    {
        s_rc_baseline_valid = true;
        return;
    }

    if (!rc.start_pressed) { return; }
    Sky_Pickup_Status_t pickup;
    Sky_Pickup_GetStatus(&pickup);
    sky_rc_last_press = (Sky_RcPress_t){rc.mode_gear, rc.action_gear, pickup.state, s_state, s_contact};
    sky_rc_presses++;
    if (rc.mode_gear == CLIMB_MODE_STAIR)
    {
        if (Sky_Pickup_IsActive() || rc.stop_pressed) { return; }
        if (rc.action_gear == CLIMB_ACTION_UP) { (void)Climb_Start(); }
        else if (rc.action_gear == CLIMB_ACTION_DOWN) { (void)Climb_StartDown(); }
        return;
    }
    if (rc.mode_gear != SKY_RC_PICKUP_MODE_GEAR || Climb_IsActive()) { return; }

    const bool place = rc.action_gear == SKY_RC_PLACE_ACTION_GEAR;
    const bool tower = rc.action_gear == SKY_RC_HIGH_GEAR;
    const bool pick = rc.action_gear == SKY_RC_PICKUP_ACTION_GEAR;
    if (!place && !tower && !pick) { return; }
    /* 复核通过也不自动续动，只有拾取完成后的新一次放置按键可以恢复。 */
    if (place && pickup.state == SKY_PICKUP_DONE &&
        s_hold_lost && s_stall_ms >= SKY_GRIPPER_STALL_MS)
    {
        M2006_State_t motor;
        if (M2006_GetState(SKY_GRIPPER_ESC_ID, &motor) == M2006_OK && hold_stable(&motor))
        {
            s_contact = true;
            s_hold_lost = false;
            s_stall_ms = 0U;
        }
    }
    if (pick && (s_state == SKY_GRIPPER_DISABLED ||
        (pickup.state == SKY_PICKUP_FAULT && pickup.failed_step == SKY_PICKUP_CLOSE &&
         pickup.error == 4 && s_state == SKY_GRIPPER_GRIPPING)))
    {
        /* 重连或空夹后只允许在低位单独回零，下一次按键再拾取。 */
        Sky_Lift_Status_t lift;
        Sky_Lift_GetStatus(&lift);
        if (lift.homed && lift.state == SKY_LIFT_HOLDING &&
            fabsf(lift.position_rad - lift.low_target_rad) <= SKY_LIFT_LOW_TOL_RAD)
        {
            (void)Sky_Gripper_Home();
        }
        return;
    }

    const bool started = tower ? Sky_Tower_Trigger() : place ? Sky_Place_Start() : Sky_Pickup_Start();
    if (started) { sky_rc_starts++; }
}

void Sky_Gripper_Update(void)
{
    Sky_RcSnapshot_t rc;
    Sky_Rc_Snapshot(&rc);
    Sky_Rc_CheckLink(rc);
    const Sky_Extension_State_t ext = Sky_Extension_Update(s_rc_frame_count != 0U && !s_rc_online);
    s_controls_ready = ext == SKY_EXT_HOLDING;
    const bool clear = ext == SKY_EXT_RETRACTING || s_controls_ready;
    Sky_Lift_Update(clear);

    /* 检测到前伸受阻后，回缩、寻顶、张爪和腕部归位并行。 */
    if (!s_started)
    {
        if (!clear) { return; }
        s_started = true;
#if SKY_GRIPPER_AUTO_HOME_ON_START
        (void)M2006_SetEnabled(SKY_GRIPPER_ESC_ID, true);
        enter_state(SKY_GRIPPER_IDLE, HAL_GetTick());
#endif
    }
    Sky_Gripper_UpdateStateMachine();
    Sky_Wrist_Update();
    Sky_Pickup_Update();
    Sky_Rc_Process(rc);

    /* ID1 自锁依赖 CAN 反馈，不依赖遥控。重新使能时以实测角为目标。 */
    M2006_State_t flip;
    if (M2006_GetState(SKY_ANGLE_ESC_ID, &flip) == M2006_OK &&
        flip.enabled != flip.online)
    {
        (void)M2006_SetEnabled(SKY_ANGLE_ESC_ID, flip.online);
    }
}

uint32_t Sky_Rc_FrameCount(void)
{
    return s_rc_frame_count;
}

bool Sky_Rc_IsOnline(void)
{
    return s_rc_online;
}
