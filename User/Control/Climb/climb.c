// 底盘上下台阶的动作顺序与行驶控制。
#include "climb.h"
#include "climb_config.h"
#include "Chassis_lift.h"
#include "board_config.h"
#include <math.h>

typedef struct
{
    float front_mm;
    float rear_mm;
    signed char drive;
    float distance_mm;
    signed char spin;
    Climb_DownEvent_e event;
} Climb_Step_t;

static const Climb_Step_t step[] =
{
    /* 上升 L1→L2：前支撑、前支撑杆上 L2、前支撑落面、抬前轮、前移、抬后轮、后支撑、后移 */
    [CLIMB_IDLE]             = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f},
    [CLIMB_FRONT_SUPPORT]    = {CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, 0,  0.0f},
    [CLIMB_FRONT_ON]         = {CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, 1,  CLIMB_FRONT_ON_MM},
    [CLIMB_FRONT_LOWER]      = {CLIMB_SUPPORT_MM, CLIMB_SUPPORT_MM, 0,  0.0f},
    [CLIMB_LIFT_FRONT]       = {CLIMB_WHEEL_MM,   CLIMB_SUPPORT_MM, 0,  0.0f},
    [CLIMB_FORWARD]          = {CLIMB_WHEEL_MM,   CLIMB_SUPPORT_MM, 1,  CLIMB_FORWARD_MM},
    [CLIMB_LIFT_REAR]        = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f, 1},
    [CLIMB_REAR_SUPPORT]     = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   1,  CLIMB_REAR_SUPPORT_MM},
    [CLIMB_ADVANCE_REAR]     = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   1,  CLIMB_ADVANCE_REAR_MM},
    [CLIMB_DONE]             = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f},
    // 车尾朝向下层，倒车下楼：后轮先下，最后前支撑退出。
    [CLIMB_DOWN_EDGE]        = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,  -1,  CLIMB_DOWN_EDGE_MM},
    [CLIMB_DOWN_REAR_DRIVE]  = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,  -1,  CLIMB_DOWN_REAR_DRIVE_MM},
    [CLIMB_DOWN_REAR_LOWER]  = {CLIMB_WHEEL_MM,   CLIMB_SUPPORT_MM, 0,  0.0f, 0, CLIMB_REAR_CLEAR},
    [CLIMB_DOWN_FRONT_DRIVE] = {CLIMB_WHEEL_MM,   CLIMB_SUPPORT_MM, -1, CLIMB_DOWN_FRONT_DRIVE_MM, 0, CLIMB_REAR_LOADED},
    [CLIMB_DOWN_FRONT_LOWER] = {CLIMB_SUPPORT_MM, CLIMB_SUPPORT_MM, 0,  0.0f, 0, CLIMB_FRONT_CLEAR},
    [CLIMB_DOWN_FRONT_OFF]   = {CLIMB_SUPPORT_MM, CLIMB_SUPPORT_MM, -1, CLIMB_DOWN_FRONT_OFF_MM, 0, CLIMB_ALL_LOADED},
    [CLIMB_DOWN_LOWER]       = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f, 0, CLIMB_SUPPORT_CLEAR},
    [CLIMB_DOWN_DONE]        = {CLIMB_WHEEL_MM,   CLIMB_WHEEL_MM,   0,  0.0f}
};

/* 由底盘任务单独更新。所有时间差用无符号减法，允许 HAL tick 回绕。 */
static volatile Climb_Stage_e stage;
static volatile Climb_Fault_e fault;
static volatile bool waiting;
static bool start_prev, stop_latched, braking, entered, stopped, moved;
static uint32_t last_ms, stage_ms, still_ms;
static float driven_mm, command_mm_s;
static volatile float distance_mm;

void Climb_Init(void)
{
    stage = CLIMB_IDLE;
    fault = CLIMB_OK;
    distance_mm = 0.0f;
    start_prev = true;
    stop_latched = false;
    waiting = braking = entered = stopped = moved = false;
    last_ms = HAL_GetTick();
}

Climb_Stage_e Climb_GetStage(void) { return stage; }
Climb_Fault_e Climb_GetFault(void) { return fault; }

float Climb_DistanceMm(void) { return distance_mm; }

Climb_DownEvent_e Climb_DownRequest(void)
{
    return waiting ? step[stage].event : CLIMB_DOWN_NONE;
}

int Climb_DebugCode(void)
{
    if (fault != CLIMB_OK) { return -(int)fault; }
    return (int)stage + (waiting ? 100 : 0);
}

static bool Active(void)
{
    return stage != CLIMB_IDLE && stage != CLIMB_DONE &&
           stage != CLIMB_DOWN_DONE && stage != CLIMB_FAULT;
}

static void Fail(Climb_Fault_e reason)
{
    fault = reason;
    stage = CLIMB_FAULT;
    waiting = false;
    Chassis_Lift_Stop();
}

static void Enter(Climb_Stage_e next, uint32_t now)
{
    stage = next;
    stage_ms = now;
    driven_mm = command_mm_s = 0.0f;
    braking = entered = moved = false;
}

static void Advance(uint32_t now)
{
    // 遥控一次倒车至后轮出边，里程模式保留原两段。
    const bool edge = CLIMB_DRIVE_HOLD && stage == CLIMB_DOWN_EDGE;
    Enter(edge ? CLIMB_DOWN_REAR_LOWER : (Climb_Stage_e)(stage + 1), now);
    // 每次确认只执行当前动作，下一次必须重新按键。
    waiting = (CLIMB_STEP_CONFIRM && Active()) ||
              (CLIMB_DRIVE_HOLD && step[stage].event != CLIMB_DOWN_NONE);
}

/* 去掉最快和最慢的轮，单轮空转不直接计入里程。多个轮一起打滑仍需人工核对。 */
static float ForwardSpeed(const float v[4])
{
    const float a = fminf(v[0], v[1]), b = fmaxf(v[0], v[1]);
    const float c = fminf(v[2], v[3]), d = fmaxf(v[2], v[3]);
    return 0.5f * (fmaxf(a, c) + fminf(b, d));
}

// 上楼前移按剩余参考里程收速。留出原速度的制动距离，实际停车仍由松键决定。
static float Climb_HoldSpeed(const Climb_Step_t *step)
{
    float left = step->distance_mm - driven_mm;
    float cap;

    if (stage >= CLIMB_DOWN_EDGE || left <= 0.0f)
    {
        return CLIMB_DRIVE_SPEED_MM_S;
    }

    cap = sqrtf(2.0f * CLIMB_DECEL_MM_S2 * left);
    return fmaxf(CLIMB_DRIVE_SPEED_MM_S, fminf(cap, CLIMB_UP_CRUISE_MM_S));
}

static float Drive(const Climb_Step_t *s, const float speed[4], bool still,
                   uint32_t now, float dt, bool held)
{
    driven_mm += (float)s->drive * ForwardSpeed(speed) * dt;
    distance_mm = driven_mm;
    if (braking)
    {
        if (!still) { return 0.0f; }
        if (driven_mm < CLIMB_PROGRESS_MM)
        {
            /* 按一下就松开，没走出有效距离：本段不跨过，等重新按住 E。 */
            Enter(stage, now);
            waiting = CLIMB_STEP_CONFIRM && Active();
        }
        else
        {
            Advance(now);
        }
        return 0.0f;
    }
    if (!CLIMB_DRIVE_HOLD)
    {
        if ((CLIMB_STEP_CONFIRM && !held) || driven_mm >= s->distance_mm)
        {
            braking = true;
            stopped = false;
            return 0.0f;
        }
        const float cap = sqrtf(2.0f * CLIMB_DECEL_MM_S2 * (s->distance_mm - driven_mm));
        command_mm_s = fminf(command_mm_s + CLIMB_ACCEL_MM_S2 * dt, CLIMB_DRIVE_SPEED_MM_S);
        command_mm_s = fminf(command_mm_s, fmaxf(cap, CLIMB_CREEP_MM_S));
        return (float)s->drive * command_mm_s;
    }
    if (!held)
    {
        if (moved)
        {
            braking = true;
            stopped = false;
        }
        return 0.0f;
    }
    moved = true;
    command_mm_s = fminf(command_mm_s + CLIMB_ACCEL_MM_S2 * dt, Climb_HoldSpeed(s));
    return (float)s->drive * command_mm_s;
}

// 只在上楼起步时校验直行，去掉左前轮的静态补偿后再比较四轮。
static bool Climb_CanRise(const ELRS_t *rc, const float speed[4], bool still)
{
    const float request = rc->left_y * CHASSIS_VX_MAX_MM_S / CHASSIS_STICK_FULL;
    if (rc->left_x || rc->right_x || request < 0.0f || request > CLIMB_DRIVE_SPEED_MM_S)
    {
        return false;
    }
    if (still)
    {
        return true;
    }

    float low = CLIMB_DRIVE_SPEED_MM_S;
    float high = 0.0f;
    for (int i = 0; i < 4; ++i)
    {
        const float wheel = speed[i] / chassis_config.wheel_scale[i];
        low = fminf(low, wheel);
        high = fmaxf(high, wheel);
    }

    // 沿用判停速度作为直行时允许的轮速差。
    return request > 0.0f && low > 0.0f && high <= CLIMB_DRIVE_SPEED_MM_S &&
           high - low <= CLIMB_STOP_MM_S;
}

static bool Climb_Start(const ELRS_t *rc, const float speed[4], bool still, uint32_t now, float *vx)
{
    if (rc->C == CLIMB_ACTION_UP && (stage == CLIMB_IDLE || stage == CLIMB_DOWN_DONE))
    {
        if (!Climb_CanRise(rc, speed, still))
        {
            return false;
        }

        // 从实测速度接管，避免行驶中切换时插入一拍停车。
        Enter(CLIMB_FRONT_SUPPORT, now);
        command_mm_s = still ? 0.0f : fminf(ForwardSpeed(speed), CLIMB_DRIVE_SPEED_MM_S);
        *vx = command_mm_s;
        distance_mm = 0.0f;
        return true;
    }
    if (still && rc->C == CLIMB_ACTION_DOWN)
    {
        Enter(CLIMB_DOWN_EDGE, now);
    }
    return still;
}

static void Climb_Lift(const Climb_Step_t *s, uint32_t now)
{
    if (now - stage_ms >= LIFT_ARM_TIMEOUT_MS + LIFT_TIMEOUT_MS)
    {
        Fail(CLIMB_TIMEOUT);
        return;
    }
    if (Chassis_Lift_AtGroups(s->front_mm, s->rear_mm))
    {
        if (stage == CLIMB_FRONT_SUPPORT)
        {
            // 到顶仍可低速接近台阶，确认越边时才清除速度并开始计程。
            stage = CLIMB_FRONT_ON;
            waiting = true;
            return;
        }
        Advance(now);
        return;
    }
    if (!entered)
    {
        entered = Chassis_Lift_MoveGroups(s->front_mm, s->rear_mm);
        if (!entered)
        {
            Fail(CLIMB_LIFT_ERROR);
        }
    }
}

static float Climb_Run(const ELRS_t *rc, const float speed[4], bool start, bool still,
                       uint32_t now, float dt)
{
    const Climb_Step_t *s = &step[stage];
    if (waiting)
    {
        // 越边只看新的按键、实测停稳和当前支撑高度，不检查摇杆回中。
        if (start && still && rc->B == CLIMB_MODE_STAIR &&
            (stage != CLIMB_FRONT_ON || Chassis_Lift_AtGroups(s->front_mm, s->rear_mm)))
        {
            waiting = false;
            Enter(stage, now);
            return 0.0f;
        }
    }
    else if (s->drive)
    {
        return Drive(s, speed, still, now, dt, rc->E == RC_HIGH);
    }
    else
    {
        Climb_Lift(s, now);
        if (s->spin && stage != CLIMB_FAULT)
        {
            return (float)s->spin * CLIMB_SPIN_MM_S;
        }
    }

    // 预升和到顶等待共用前推行程，松杆立即请求停车，横移和转向不参与解算。
    if (stage == CLIMB_FRONT_SUPPORT || (stage == CLIMB_FRONT_ON && waiting))
    {
        const float request = rc->left_y * CHASSIS_VX_MAX_MM_S / CHASSIS_STICK_FULL;
        const float target = fmaxf(0.0f, fminf(request, CLIMB_DRIVE_SPEED_MM_S));
        command_mm_s = fminf(target, command_mm_s + CLIMB_ACCEL_MM_S2 * dt);
        return command_mm_s;
    }
    return 0.0f;
}

bool Climb_Update(const ELRS_t *rc, bool online, bool wheels_ok,
                  const float speed[4], Climb_DownEvent_e event, float *vx)
{
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - last_ms;
    last_ms = now;
    *vx = 0.0f;
    /* E 必须先见到松开，再按下才触发。保持按下不会跨段。 */
    const bool confirm = rc->E == RC_HIGH;
    const bool start = online && confirm && !start_prev && elapsed <= CLIMB_MAX_GAP_MS;
    start_prev = !online || rc->E != RC_LOW;

    /* D 为发射机自锁键。只有同一次连接内的 +100 → -100 才尝试复位。
     * 二态按键出现中间值时，禁止放行，不把它解释为正常解除。 */
    const bool stop_pressed = rc->D != RC_LOW;
    const bool reset = online && stop_latched && rc->D == RC_LOW && elapsed <= CLIMB_MAX_GAP_MS;
    stop_latched = online && rc->D == RC_HIGH;

    bool slow = wheels_ok;
    for (unsigned i = 0; i < 4; ++i)
    {
        if (fabsf(speed[i]) > CLIMB_STOP_MM_S) { slow = false; }
    }
    if (!stopped || !slow) { still_ms = now; }
    stopped = slow;
    const bool still = slow && now - still_ms >= CLIMB_STILL_MS;

    if (stage == CLIMB_FAULT)
    {
        if (reset && rc->E == RC_LOW && still && Chassis_Lift_ResetStop())
        {
            Climb_Init();
        }
        return true;
    }
    if (Chassis_Lift_Fault()) { Fail(CLIMB_LIFT_ERROR); return true; }
    if (!Active())
    {
        if (!online || !wheels_ok || stop_pressed) { return true; }
        if (!start || rc->B != CLIMB_MODE_STAIR ||
            !Chassis_Lift_AtGroups(CLIMB_WHEEL_MM, CLIMB_WHEEL_MM)) { return false; }
        return Climb_Start(rc, speed, still, now, vx);
    }

    if (!online) { Fail(CLIMB_RC_LOST); }
    else if (stop_pressed) { Fail(CLIMB_STOPPED); }
    else if (!wheels_ok) { Fail(CLIMB_WHEEL_LOST); }
    else if (elapsed > CLIMB_MAX_GAP_MS) { Fail(CLIMB_CONTROL_GAP); }
    if (stage == CLIMB_FAULT) { return true; }

    // 外部确认只替代本次按键，不代替前进指令，也不保存提前到达的事件。
    const bool confirmed = event != CLIMB_DOWN_NONE && event == Climb_DownRequest();
    *vx = Climb_Run(rc, speed, start || confirmed, still, now, (float)elapsed * 0.001f);
    return true;
}
