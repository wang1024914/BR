#include "Sky_pickup.h"
#include "Chassis_lift.h"
#include <math.h>
#include <stddef.h>
#include "main.h"
#include "Pickup_config.h"
#include "Lift_config.h"
#include "Motor_config.h"
#include "Sky_gripper.h"
#include "Sky_lift.h"

static Sky_Pickup_Status_t s_pickup;
static uint32_t s_step_ms, s_settle_ms;
static float s_sync_position_rad;
static bool s_retract_paused;

bool Sky_Pickup_IsActive(void)
{
    return s_pickup.state >= SKY_PICKUP_EXTEND ||
           (s_pickup.state >= SKY_PICKUP_LOWER && s_pickup.state <= SKY_PICKUP_RETRACT);
}

static void Enter(Sky_Pickup_State_t state)
{
    const uint32_t now = HAL_GetTick();
    if (s_pickup.state == SKY_PICKUP_SYNC) { s_pickup.sync_ms = now - s_step_ms; }
    else if (s_pickup.state == SKY_PICKUP_RETRACT) { s_pickup.retract_ms = now - s_step_ms; }
    s_pickup.state = state;
    s_step_ms = now;
    s_settle_ms = 0U;
    s_retract_paused = false;
}

static bool ExtensionAt(const M2006_State_t *axis, float target_mm, float tolerance_mm)
{
    return fabsf(axis->position_mm - target_mm) <= tolerance_mm &&
           fabsf(axis->speed_rad_s) <= SKY_EXTENSION_STALL_SPEED_RAD_S;
}

/* 上抬补偿用于抵消负载，回缩以标定水平位为准。 */
static bool WristAtCarryAngle(float rad)
{
    return rad >= SKY_WRIST_HORIZONTAL_RAD - SKY_RETRACT_SAG_RAD &&
           rad <= SKY_PICKUP_WRIST_LEVEL_RAD + SKY_PICKUP_LEVEL_TOL_RAD;
}

static bool ExtensionMoving(void)
{
    return s_pickup.state == SKY_PICKUP_EXTEND || s_pickup.state == SKY_PICKUP_RETRACT ||
           s_pickup.state == SKY_PLACE_EXTEND || s_pickup.state == SKY_PLACE_RETRACT ||
           s_pickup.state == SKY_TOWER_EXTEND;
}

static void StopMotion(void)
{
    Chassis_Lift_Stop();
    Sky_Lift_Hold();
    if (ExtensionMoving())
    {
        (void)M2006_HoldPosition(M3508_EXTENSION_ID, 0.0f);
    }
    DM4310_V12_Status_t wrist;
    if (DM4310_V12_GetStatus(&wrist) == DM4310_V12_OK && wrist.online && wrist.output_position_valid)
    {
        (void)Sky_Wrist_SetMotorAngleRad(wrist.output_position_rad);
    }
    M2006_State_t motor;
    if (M2006_GetState(SKY_ANGLE_ESC_ID, &motor) == M2006_OK && motor.online && motor.enabled)
    {
        (void)Sky_Angle_SetAngleRad(motor.angle_rad);
    }
    Sky_Gripper_Status_t grip;
    if (Sky_Gripper_GetStatus(&grip) == M2006_OK && grip.online && grip.homed &&
        (grip.state == SKY_GRIPPER_CLOSING || grip.state == SKY_GRIPPER_OPENING))
    {
        (void)Sky_Gripper_Hold();
    }
}

static void Fail(int error)
{
    s_pickup.failed_step = s_pickup.state;
    StopMotion();
    s_pickup.error = error;
    Enter(SKY_PICKUP_FAULT);
}

static void Advance(bool accepted, Sky_Pickup_State_t next)
{
    if (accepted) { Enter(next); }
    else { Fail(3); }
}

void Sky_Pickup_Init(void)
{
    s_pickup = (Sky_Pickup_Status_t){0};
}

static bool ReadFeedback(Sky_Gripper_Status_t *grip, DM4310_V12_Status_t *wrist,
                         M2006_State_t *flip, M2006_State_t *axis)
{
    return Sky_Gripper_GetStatus(grip) == M2006_OK && grip->online &&
           grip->state != SKY_GRIPPER_FAULT && grip->state != SKY_GRIPPER_DISABLED &&
           DM4310_V12_GetStatus(wrist) == DM4310_V12_OK && wrist->online &&
           wrist->parameters_ready && wrist->output_position_valid && wrist->error_code <= 1U &&
           HAL_GetTick() - wrist->output_position_tick <= DM4310_V12_OFFLINE_TIMEOUT_MS &&
           M2006_GetState(SKY_ANGLE_ESC_ID, flip) == M2006_OK && flip->online &&
           M2006_GetState(M3508_EXTENSION_ID, axis) == M2006_OK &&
           axis->online && axis->enabled && axis->mode == M2006_MODE_POSITION;
}

bool Sky_Pickup_Start(void)
{
    Sky_Gripper_Status_t grip;
    DM4310_V12_Status_t wrist;
    M2006_State_t flip;
    M2006_State_t axis;
    Sky_Lift_Status_t lift;
    if (Sky_Pickup_IsActive()) { return false; }
    Sky_Lift_GetStatus(&lift);
    const bool valid = lift.homed && lift.state != SKY_LIFT_FAULT &&
                       ReadFeedback(&grip, &wrist, &flip, &axis) && grip.homed &&
                       grip.state == SKY_GRIPPER_OPEN;
    const bool at_pickup = valid && ExtensionAt(&axis, SKY_PICKUP_EXTENSION_MM, SKY_PICKUP_EXTENSION_TOL_MM);
    if (!valid || (at_pickup ? !Sky_Lift_MoveBelowTop(SKY_LIFT_TOP_TO_LOW_RAD) :
        M2006_SetLinearMm(M3508_EXTENSION_ID, SKY_PICKUP_EXTENSION_MM) != M2006_OK))
    {
        if (s_pickup.state != SKY_PICKUP_FAULT) { s_pickup.error = valid ? 3 : 6; }
        return false;
    }
    s_pickup = (Sky_Pickup_Status_t){0};
    Enter(at_pickup ? SKY_PICKUP_LOWER : SKY_PICKUP_EXTEND);
    return true;
}

static bool RaiseForPlacement(float margin_rad)
{
    return Sky_Lift_MoveBelowTop(margin_rad) && Chassis_Lift_Move(SKY_TOWER_CHASSIS_MM);
}

static bool StartPlacement(bool tower)
{
    const float rear_mm = SKY_PICKUP_EXTENSION_MM - SKY_PICKUP_RETRACT_MM;
    if (!(SKY_PLACE_RETURN_MM >= SKY_PICKUP_EXTENSION_MM &&
          SKY_PLACE_EXTENSION_MM >= SKY_PLACE_RETURN_MM && SKY_PLACE_EXTENSION_MM <= 0.0f &&
          SKY_PLACE_TOP_MARGIN_RAD > SKY_PLACE_APPROACH_RAD && SKY_PLACE_TOP_MARGIN_RAD <= SKY_LIFT_TOP_TO_LOW_RAD &&
          SKY_PLACE_WRIST_RAD >= SKY_WRIST_MOTOR_MIN_RAD && SKY_PLACE_WRIST_RAD <= SKY_WRIST_MOTOR_MAX_RAD))
    {
        s_pickup.error = 7;
        return false;
    }

    Sky_Gripper_Status_t grip;
    DM4310_V12_Status_t wrist;
    M2006_State_t flip, axis;
    Sky_Lift_Status_t lift;
    Sky_Lift_GetStatus(&lift);
    bool ready = ReadFeedback(&grip, &wrist, &flip, &axis) && flip.enabled &&
                 lift.homed && lift.state == SKY_LIFT_HOLDING && Chassis_Lift_At(0.0f);
    if (tower)
    {
        ready = ready && grip.homed && grip.state == SKY_GRIPPER_OPEN &&
                axis.position_mm >= SKY_PICKUP_EXTENSION_MM - SKY_EXTENSION_TOL_MM;
    }
    else
    {
        ready = ready && grip.contact && ExtensionAt(&axis, rear_mm, SKY_EXTENSION_TOL_MM) &&
                fabsf(lift.position_rad - (lift.top_reference_rad - SKY_PICKUP_TOP_MARGIN_RAD)) <= SKY_PICKUP_HEIGHT_TOL_RAD &&
                WristAtCarryAngle(wrist.output_position_rad);
    }
    if (!ready)
    {
        s_pickup.error = 6;
        return false;
    }
    if (Sky_Wrist_SetMotorAngleRad(tower ? SKY_WRIST_STARTUP_RAD : SKY_PLACE_WRIST_RAD) != DM4310_V12_OK ||
        (!tower && !RaiseForPlacement(SKY_PLACE_APPROACH_RAD)))
    {
        StopMotion();
        s_pickup.error = 3;
        return false;
    }
    s_pickup = (Sky_Pickup_Status_t){0};
    Enter(tower ? SKY_TOWER_UPRIGHT : SKY_PLACE_RAISE);
    return true;
}

bool Sky_Place_Start(void)
{
    return s_pickup.state == SKY_PICKUP_DONE && StartPlacement(false);
}

bool Sky_Tower_Trigger(void)
{
    if (s_pickup.state != SKY_TOWER_WAIT) { return !Sky_Pickup_IsActive() && StartPlacement(true); }
    Enter(SKY_TOWER_RETURN);
    return true;
}

void Sky_Pickup_Cancel(void)
{
    if (Sky_Pickup_IsActive())
    {
        StopMotion();
        Enter(SKY_PICKUP_IDLE);
    }
}

void Sky_Pickup_GetStatus(Sky_Pickup_Status_t *out)
{
    if (out != NULL) { *out = s_pickup; }
}

static bool Settled(bool ready, uint32_t now, uint32_t duration_ms)
{
    if (!ready) { s_settle_ms = 0U; return false; }
    if (s_settle_ms == 0U) { s_settle_ms = now; }
    return now - s_settle_ms >= duration_ms;
}

void Sky_Pickup_Update(void)
{
    if (!Sky_Pickup_IsActive()) { return; }
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - s_step_ms;
    Sky_Lift_Status_t lift;
    Sky_Gripper_Status_t grip;
    DM4310_V12_Status_t wrist;
    M2006_State_t flip;
    M2006_State_t axis;
    Sky_Lift_GetStatus(&lift);
    if (Chassis_Lift_Fault() || lift.state == SKY_LIFT_FAULT || !ReadFeedback(&grip, &wrist, &flip, &axis))
    {
        Fail(1);
        return;
    }
    s_pickup.wrist_rad = wrist.output_position_rad;
    const bool extending = ExtensionMoving();
    const uint32_t timeout = extending ? SKY_EXTENSION_TIMEOUT_MS : SKY_PICKUP_STEP_TIMEOUT_MS;
    if (s_pickup.state != SKY_TOWER_WAIT && elapsed >= timeout) { Fail(2); return; }

    if (!grip.contact && ((s_pickup.state >= SKY_PICKUP_SYNC && s_pickup.state <= SKY_PICKUP_RETRACT) ||
                          s_pickup.state >= SKY_TOWER_LIFT || s_pickup.state == SKY_PLACE_RAISE ||
                          s_pickup.state == SKY_PLACE_EXTEND || s_pickup.state == SKY_PLACE_POSITION))
    {
        Fail(4);
        return;
    }

    const float rear_mm = SKY_PICKUP_EXTENSION_MM - SKY_PICKUP_RETRACT_MM;
    const float pickup_height = lift.top_reference_rad - SKY_PICKUP_TOP_MARGIN_RAD;
    const bool at_height = lift.state == SKY_LIFT_HOLDING &&
                           fabsf(lift.position_rad - pickup_height) <= SKY_PICKUP_HEIGHT_TOL_RAD;
    switch (s_pickup.state)
    {
    case SKY_PICKUP_EXTEND:
        if (ExtensionAt(&axis, SKY_PICKUP_EXTENSION_MM, SKY_PICKUP_EXTENSION_TOL_MM))
        {
            if (!Sky_Lift_MoveBelowTop(SKY_LIFT_TOP_TO_LOW_RAD)) { Fail(3); break; }
            Enter(SKY_PICKUP_LOWER);
        }
        break;
    case SKY_PICKUP_LOWER:
        if (lift.state == SKY_LIFT_HOLDING)
        {
            if (Sky_Wrist_SetMotorAngleRad(SKY_PICKUP_WRIST_GRAB_RAD) != DM4310_V12_OK) { Fail(3); break; }
            Enter(SKY_PICKUP_TILT);
        }
        break;
    case SKY_PICKUP_TILT:
        if (Settled(fabsf(wrist.output_position_rad - SKY_PICKUP_WRIST_GRAB_RAD) <= SKY_PICKUP_GRAB_TOL_RAD, now, SKY_PICKUP_SETTLE_MS))
        {
            if (Sky_Gripper_Close() != M2006_OK) { Fail(3); break; }
            Enter(SKY_PICKUP_CLOSE);
        }
        break;
    case SKY_PICKUP_CLOSE:
        if (grip.state == SKY_GRIPPER_GRIPPING)
        {
            if (!grip.contact) { Fail(4); break; }
            /* 只设一次升降目标，按实测离地行程启动另外两轴。 */
            s_sync_position_rad = lift.position_rad + SKY_PICKUP_SYNC_RISE_RAD;
            if (SKY_PICKUP_SYNC_RISE_RAD <= 0.0f ||
                s_sync_position_rad >= pickup_height ||
                !Sky_Lift_MoveBelowTop(SKY_PICKUP_TOP_MARGIN_RAD))
            {
                Fail(3);
                break;
            }
            Enter(SKY_PICKUP_PRELIFT);
        }
        break;
    case SKY_PICKUP_PRELIFT:
        if (lift.position_rad >= s_sync_position_rad)
        {
            /* 自动补偿与遥控翻转累加到同一连续目标，保留未完成的转角。 */
            Enter(SKY_PICKUP_SYNC);
            if (Sky_Wrist_SetMotorAngleRad(SKY_PICKUP_WRIST_LEVEL_RAD) != DM4310_V12_OK ||
                Sky_Angle_RotateDeltaRad(SKY_PICKUP_FLIP_RAD) != M2006_OK)
            {
                Fail(3);
            }
        }
        break;
    case SKY_PICKUP_SYNC:
    {
        if (!flip.enabled) { Fail(1); break; }
        s_pickup.command_rad = Sky_Wrist_CommandRad();
        s_pickup.torque_nm = wrist.torque_nm;
        const float drift = fabsf(wrist.output_position_rad - s_pickup.command_rad);
        if (drift > s_pickup.peak_drift_rad)
        {
            s_pickup.peak_drift_rad = drift;
            s_pickup.peak_age_ms = HAL_GetTick() - wrist.output_position_tick;
        }
        if (drift >= SKY_PICKUP_DRIFT_MAX_RAD) { Fail(5); break; }

        const bool flipped = fabsf(flip.angle_error_rad) <= SKY_PICKUP_FLIP_TOL_RAD;
        if (!at_height || !flipped || !WristAtCarryAngle(wrist.output_position_rad)) { break; }
        if (SKY_PICKUP_RETRACT_MM == 0.0f) { Enter(SKY_PICKUP_DONE); }
        else if (M2006_SetLinearMm(M3508_EXTENSION_ID, rear_mm) != M2006_OK) { Fail(3); }
        else { Enter(SKY_PICKUP_RETRACT); }
        break;
    }
    case SKY_PICKUP_RETRACT:
        if (s_retract_paused)
        {
            if (!Settled(at_height, now, SKY_PICKUP_RETRACT_RESUME_MS)) { break; }
            if (M2006_SetLinearMm(M3508_EXTENSION_ID, rear_mm) != M2006_OK) { Fail(3); break; }
            s_retract_paused = false;
        }
        else if (!at_height)
        {
            if (M2006_HoldPosition(M3508_EXTENSION_ID, 0.0f) != M2006_OK) { Fail(3); break; }
            s_settle_ms = 0U;
            s_retract_paused = true;
        }
        else if (ExtensionAt(&axis, rear_mm, SKY_EXTENSION_TOL_MM)) { Enter(SKY_PICKUP_DONE); }
        break;
    /* 塔上取块：竖直升高、前伸，再落腕夹紧。 */
    case SKY_TOWER_UPRIGHT:
        if (fabsf(wrist.output_position_rad - SKY_WRIST_STARTUP_RAD) > SKY_PICKUP_GRAB_TOL_RAD) { break; }
        Advance(RaiseForPlacement(SKY_PLACE_TOP_MARGIN_RAD), SKY_TOWER_RAISE);
        break;
    case SKY_TOWER_RAISE:
        if (lift.state != SKY_LIFT_HOLDING || !Chassis_Lift_At(SKY_TOWER_CHASSIS_MM)) { break; }
        Advance(M2006_SetLinearMm(M3508_EXTENSION_ID, SKY_PLACE_EXTENSION_MM) == M2006_OK, SKY_TOWER_EXTEND);
        break;
    case SKY_TOWER_GRAB:
        if (fabsf(wrist.output_position_rad - SKY_PLACE_WRIST_RAD) > SKY_PICKUP_GRAB_TOL_RAD) { break; }
        Advance(Sky_Gripper_Close() == M2006_OK, SKY_TOWER_CLOSE);
        break;
    case SKY_TOWER_CLOSE:
        if (grip.state != SKY_GRIPPER_GRIPPING) { break; }
        if (!grip.contact) { Fail(4); }
        else Advance(Sky_Lift_MoveBelowTop(fmaxf(SKY_PLACE_APPROACH_RAD, SKY_PLACE_TOP_MARGIN_RAD - SKY_TOWER_RISE_RAD)), SKY_TOWER_LIFT);
        break;
    case SKY_TOWER_LIFT:
        if (lift.state != SKY_LIFT_HOLDING) { break; }
        Advance(Sky_Wrist_SetMotorAngleRad(SKY_TOWER_WRIST_RAD) == DM4310_V12_OK, SKY_TOWER_TILT);
        break;
    case SKY_TOWER_TILT:
        if (fabsf(wrist.output_position_rad - SKY_TOWER_WRIST_RAD) <= SKY_PICKUP_LEVEL_TOL_RAD) { Enter(SKY_TOWER_WAIT); }
        break;
    case SKY_TOWER_WAIT:  // 留给 A/B 翻转，第二次触发后再放回
        break;
    case SKY_TOWER_RETURN:
        if (!flip.enabled || fabsf(flip.angle_error_rad) > SKY_PICKUP_FLIP_TOL_RAD) { break; }
        Advance(Sky_Wrist_SetMotorAngleRad(SKY_PLACE_WRIST_RAD) == DM4310_V12_OK, SKY_TOWER_LEVEL);
        break;
    case SKY_TOWER_LEVEL:
        if (fabsf(wrist.output_position_rad - SKY_PLACE_WRIST_RAD) > SKY_PICKUP_LEVEL_TOL_RAD) { break; }
        Advance(Sky_Lift_MoveBelowTop(SKY_PLACE_TOP_MARGIN_RAD), SKY_PLACE_POSITION);
        break;
    case SKY_PLACE_RAISE:
    case SKY_PLACE_POSITION:
        if (lift.state != SKY_LIFT_HOLDING || !Chassis_Lift_At(SKY_TOWER_CHASSIS_MM) || !flip.enabled ||
            fabsf(wrist.output_position_rad - SKY_PLACE_WRIST_RAD) > SKY_PICKUP_LEVEL_TOL_RAD ||
            fabsf(flip.angle_error_rad) > SKY_PICKUP_FLIP_TOL_RAD) { break; }
        if (s_pickup.state == SKY_PLACE_RAISE)
        {
            Advance(M2006_SetLinearMm(M3508_EXTENSION_ID, SKY_PLACE_EXTENSION_MM) == M2006_OK, SKY_PLACE_EXTEND);
        }
        else Advance(Sky_Gripper_Open() == M2006_OK, SKY_PLACE_RELEASE);
        break;
    case SKY_TOWER_EXTEND:
    case SKY_PLACE_EXTEND:
    {
        const bool tower = s_pickup.state == SKY_TOWER_EXTEND;
        const float target = tower ? SKY_WRIST_STARTUP_RAD : SKY_PLACE_WRIST_RAD;
        if (lift.state != SKY_LIFT_HOLDING ||
            fabsf(wrist.output_position_rad - target) > SKY_PICKUP_LEVEL_TOL_RAD) { Fail(5); break; }
        if (!ExtensionAt(&axis, SKY_PLACE_EXTENSION_MM, SKY_PLACE_EXTENSION_TOL_MM) ||
            !Chassis_Lift_At(SKY_TOWER_CHASSIS_MM)) { break; }
        if (M2006_HoldPosition(M3508_EXTENSION_ID, 0.0f) != M2006_OK) { Fail(3); break; }
        if (tower) { Advance(Sky_Wrist_SetMotorAngleRad(SKY_PLACE_WRIST_RAD) == DM4310_V12_OK, SKY_TOWER_GRAB); }
        else { Advance(Sky_Lift_MoveBelowTop(SKY_PLACE_TOP_MARGIN_RAD), SKY_PLACE_POSITION); }
        break;
    }
    case SKY_PLACE_RELEASE:
        if (grip.state != SKY_GRIPPER_OPEN &&
            !(grip.state == SKY_GRIPPER_OPENING && grip.gap_mm >= SKY_PLACE_RELEASE_GAP_MM)) { break; }
        Advance(Sky_Wrist_SetMotorAngleRad(SKY_WRIST_STARTUP_RAD) == DM4310_V12_OK, SKY_PLACE_UPRIGHT);
        break;
    case SKY_PLACE_UPRIGHT:
        if (grip.state != SKY_GRIPPER_OPEN ||
            fabsf(wrist.output_position_rad - SKY_WRIST_STARTUP_RAD) > SKY_PICKUP_GRAB_TOL_RAD) { break; }
        Enter(SKY_PLACE_RETRACT);
        if (M2006_SetLinearMm(M3508_EXTENSION_ID, SKY_PLACE_RETURN_MM) != M2006_OK ||
            !Sky_Lift_MoveBelowTop(SKY_LIFT_TOP_TO_LOW_RAD) ||
            (!Chassis_Lift_At(0.0f) && !Chassis_Lift_Move(0.0f))) { Fail(3); }
        break;
    case SKY_PLACE_RETRACT:
        if (ExtensionAt(&axis, SKY_PLACE_RETURN_MM, SKY_EXTENSION_TOL_MM)) { Enter(SKY_PLACE_LOWER); }
        break;
    case SKY_PLACE_LOWER:
        if (lift.state == SKY_LIFT_HOLDING && Chassis_Lift_At(0.0f)) { Enter(SKY_PICKUP_DONE); }
        break;
    default:
        break;
    }
}
