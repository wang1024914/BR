/* 只模拟板级收发和电机动力学。直接链接固件的控制器、遥控解析、PID 和 DJI 驱动。 */
#include "climb.h"
#include "climb_config.h"
#include "Chassis_lift.h"
#include "chassis_control.h"
#include "board_config.h"
#include "dji_motor.h"
#include "rs02_motor.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

static uint32_t tick = UINT32_MAX - 1501U;
static uint8_t *dma;
static int cursor, e, d, y, down, corrupt, silent, skip, motion, lift_error;
static int b_raw = 1811, c_high, d_mid, e_mid, x, yaw;
static float angle[4], rate[4];
static int16_t test_bias[4];
static int test_slow_pair;
static bool test_jam;
extern volatile uint32_t chassis_lift_fault;
extern volatile float chassis_lift_speed_mm_s[4], chassis_lift_target_mm;
static BSP_CAN_RxCallback_t receive;
UART_HandleTypeDef huart7 = {UART7, NULL};
uint32_t HAL_GetTick(void) { return tick; }
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u, uint8_t *buf, uint16_t n)
{
    assert(u == &huart7 && n == 64);
    dma = buf;
    cursor = 0;
    return HAL_OK;
}

static void Frame(void)
{
    uint8_t f[26] = {0xC8, 24, 0x16};
    /* 按发射机 CH1~12 的线序生成原始帧，不复用待测的通道映射。 */
    int ch[12] = {992+yaw,992,992+y,992+x,172,b_raw,c_high ? 1811 : (down ? 992 : 172),
                  d_mid ? 992 : (d ? 1811 : 172),e_mid ? 992 : (e ? 1811 : 172),992,1811,992};
    for (int i = 0; i < 132; i++) { f[3+i/8] |= ((ch[i/11] >> (i%11)) & 1) << (i%8); }
    for (int i = 2; i < 25; i++)
    {
        f[25] ^= f[i];
        for (int j = 0; j < 8; j++) { f[25] = (f[25] << 1) ^ ((f[25] & 128) ? 0xd5 : 0); }
    }
    f[25] ^= corrupt;
    for (int i = 0; i < 26; i++)
    {
        dma[cursor++] = f[i];
        if (cursor == 64) { HAL_UARTEx_RxEventCallback(&huart7, 64); cursor = 0; }
    }
    if (cursor) { HAL_UARTEx_RxEventCallback(&huart7, cursor); }
}

BSP_CAN_Status_e BSP_CAN_RegisterRxCallback(BSP_CAN_Bus_e bus, BSP_CAN_RxCallback_t cb)
{
    if (bus == chassis_config.can_bus) { receive = cb; }
    return BSP_CAN_OK;
}
BSP_CAN_Status_e BSP_CAN_Send(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *f)
{
    assert(bus == chassis_config.can_bus && f->length == 8);
    return BSP_CAN_OK;
}
BSP_CAN_Status_e RS02_PrepareSpeed(uint8_t id, float a, float t, uint32_t ms)
{
    assert(id && a && t && ms);
    return BSP_CAN_OK;
}
uint8_t RS02_SpeedReady(uint8_t id) { return id > 0; }
BSP_CAN_Status_e RS02_Enable(uint8_t id) { assert(id); return BSP_CAN_OK; }
BSP_CAN_Status_e RS02_ReadMechPos(uint8_t id) { assert(id); return BSP_CAN_OK; }
BSP_CAN_Status_e RS02_SetSpeed(uint8_t id, float v)
{
    // 前组为一号和四号，后组为二号和三号，模拟同一组两台电机一起受限。
    const int pair = (id == 1 || id == 4) ? 1 : 2;
    if (pair == test_slow_pair)
    {
        const float limit = test_jam ? 0.0f : 150.0f / LIFT_MM_PER_RAD;
        v = fminf(limit, fmaxf(-limit, v));
    }
    rate[id-1] = v;
    return BSP_CAN_OK;
}
BSP_CAN_Status_e RS02_Stop(uint8_t id) { return RS02_SetSpeed(id, 0); }
uint8_t RS02_GetFeedback(uint8_t id, RS02_Feedback_t *out)
{
    *out = (RS02_Feedback_t){.state=2, .fault=lift_error, .mech_rad=angle[id-1],
        .speed_rad_s=rate[id-1], .torque_nm=(id % 2 ? id : -id),
        .mech_valid=1, .mech_ms=tick, .last_rx_ms=tick};
    return 1;
}

static DJI_Motor_t *Wheel(int i) { return DJI_Motor_Get_M3508(chassis_config.motor_id[i]); }
static void Run(unsigned ms)
{
    for (unsigned n = 0; n < ms; n++)
    {
        ++tick;
        if (!silent && tick % 5 == 0) { Frame(); }
        for (int i = 0; i < 4; i++)
        {
            angle[i] += rate[i]*0.001f;
            if (skip == i+1) { continue; }
            int16_t rpm = Wheel(i)->target_speed + test_bias[i];
            if (motion == 1) { rpm = 0; }
            if (motion == 2) { rpm = -rpm; }
            if (motion == 3) { rpm = 30 * chassis_config.wheel_dir[i]; }
            if (motion == 4) { rpm = i ? 0 : 4000; }
            if (motion == 5) { rpm = -500 * chassis_config.wheel_dir[i]; }
            BSP_CAN_Frame_t f = {.id=0x200U+chassis_config.motor_id[i], .length=8};
            f.data[2] = (uint16_t)rpm >> 8;
            f.data[3] = (uint8_t)rpm;
            receive(chassis_config.can_bus, &f);
        }
        Chassis_Control_Update();
        Chassis_Lift_Update();
    }
}
static void Halted(void)
{
    for (int i = 0; i < 4; i++) { assert(Wheel(i)->target_speed == 0); }
}

static void StopBeforeClimb(void)
{
    x=y=yaw=0;
    Frame();
    /* 四轮按斜坡归零，下一拍才收到零速反馈，此后还要连续静止。 */
    const unsigned limit = (unsigned)ceilf(1000.0f*CHASSIS_MOTOR_MAX_RPM/CHASSIS_MOTOR_DECEL_RPM_S);
    for (unsigned n=0; n<limit+1; ++n)
    {
        Run(1);
        if (!Wheel(0)->target_speed && !Wheel(1)->target_speed &&
            !Wheel(2)->target_speed && !Wheel(3)->target_speed) { break; }
    }
    Halted();
    Run(CLIMB_STILL_MS+1U);
}

static void CheckRpm(const float expected[4])
{
    for (int i=0; i<4; i++)
    {
        assert(fabsf((float)Wheel(i)->target_speed) <= CHASSIS_MOTOR_MAX_RPM);
        assert(fabsf(Wheel(i)->target_speed - expected[i]) < 1.1f);
    }
}

// 非零系数仅用于主机验证，不作为实车参数。
static void Test_Feed(void)
{
    for (int i = 0; i < 4; i++)
    {
        PID_t *pid = Wheel(i)->speed_pid;
        pid->kv = 0.1f * (i + 1);
        pid->ka = 0.01f;
    }
    y = 960;
    Frame();
    Run(50);
    for (int i = 0; i < 4; i++)
    {
        PID_t *pid = Wheel(i)->speed_pid;
        float rate = CHASSIS_MOTOR_ACCEL_RPM_S * chassis_config.wheel_dir[i];
        rate *= chassis_config.wheel_scale[i] / chassis_config.wheel_scale[0];
        assert(fabsf(pid->feed - pid->kv * pid->set - pid->ka * rate) < 1.0f);
        assert(fabsf(pid->out - pid->pout - pid->iout - pid->feed) < 0.01f);
    }
    Run(500);
    PID_t *pid = Wheel(0)->speed_pid;
    assert(fabsf(pid->feed - pid->kv * pid->set) < 1.0f);
    y = -960;
    Frame();
    Run(10);
    assert(pid->feed < pid->kv * pid->set);
    for (int n = 0; n < 500 && pid->set > CHASSIS_SPEED_I_RESET_RPM; n++)
    {
        Run(1);
    }
    assert(fabsf(pid->set) <= CHASSIS_SPEED_I_RESET_RPM && pid->feed == 0);
    for (int n = 0; n < 10; n++)
    {
        Run(1);
        if (fabsf(pid->set) <= CHASSIS_SPEED_I_RESET_RPM)
        {
            assert(pid->feed == 0);
        }
    }
    assert(pid->feed < 0);
    d = 1;
    Frame();
    Run(1);
    Halted();
    for (int i = 0; i < 4; i++)
    {
        assert(Wheel(i)->speed_pid->feed == 0);
    }
}

static void Test_SpeedPI(void)
{
    PID_t pid = *Wheel(0)->speed_pid;
    float out;

    for (int i = 0; i < 4; ++i)
    {
        assert(Wheel(i)->speed_pid->mode == PID_CHASSIS_SPEED);
        assert(Wheel(i)->speed_pid->kp == CHASSIS_SPEED_KP);
        assert(Wheel(i)->speed_pid->ki == CHASSIS_SPEED_KI);
    }
    assert(motor_3508_speed.ID3.mode == PID_SPEED);
    assert(motor_3508_angle.ID4.mode == PID_POSITION);

    // 固定误差验证积分累积，停转保留比例制动。
    for (int n = 0; n < 1000; ++n)
    {
        PID_Calc(&pid, 1000, 900);
    }
    assert(pid.iout == CHASSIS_SPEED_I_MAX);
    PID_Calc(&pid, 3000, 0);
    assert(pid.iout == CHASSIS_SPEED_I_MAX);
    PID_Calc(&pid, 1000, 2000);
    assert(pid.iout < CHASSIS_SPEED_I_MAX && pid.iout > 0);
    out = PID_Calc(&pid, 0, 100);
    assert(pid.iout == 0 && out == -100 * pid.kp);
    assert(PID_Calc(&pid, 0, 0) == 0);

    // 用较小的测试输出上限单独触发正负饱和。
    pid.max_out = 1000;
    for (int sign = -1; sign <= 1; sign += 2)
    {
        PID_Clear(&pid);
        PID_Calc(&pid, sign * 1000, sign * 800);
        assert(pid.iout == 0 && pid.out == sign * pid.max_out);
        PID_Calc(&pid, sign * 1000, sign * 950);
        assert(sign * pid.iout > 0);
        PID_Calc(&pid, -sign * 1000, -sign * 950);
        assert(pid.iout == 0);
        PID_Calc(&pid, sign * CHASSIS_SPEED_I_RESET_RPM, 0);
        assert(pid.iout == 0);
        PID_Clear(&pid);
        pid.feed = sign * 600;
        PID_Calc(&pid, sign * 1000, sign * 950);
        assert(pid.iout == 0 && pid.out == sign * pid.max_out);
        PID_Clear(&pid);
        assert(pid.feed == 0);
    }
    Test_Feed();
}

static void TestRamp(void)
{
    const float rpm = CHASSIS_VX_MAX_MM_S*60.0f*19.0f/(PI*127.0f);
    const float forward[] = {1.06f*rpm,-rpm,rpm,-rpm};
    const float reverse[] = {-1.06f*rpm,rpm,-rpm,rpm};
    y=960; Frame();
    for (int n=1; n<=500; ++n)
    {
        Run(1);
        const float expected = fminf(forward[0], n*CHASSIS_MOTOR_ACCEL_RPM_S*0.001f);
        assert(fabsf(Wheel(0)->target_speed - expected) < 1.1f);
    }
    CheckRpm(forward);
    y=-960; Frame();
    int zero_seen=0;
    for (int n=1; n<=750; ++n)
    {
        const int before=Wheel(0)->target_speed;
        Run(1);
        const int after=Wheel(0)->target_speed;
        const float rate_limit = before>0 ? CHASSIS_MOTOR_DECEL_RPM_S : CHASSIS_MOTOR_ACCEL_RPM_S;
        assert(after<=before && before-after<=ceilf(rate_limit*0.001f));
        if (!after) { zero_seen=1; }
        if (after<0) { assert(zero_seen); }
    }
    CheckRpm(reverse);
    y=0; Frame();
    for (int n=1; n<=300; ++n)
    {
        Run(1);
        const float expected = fminf(0.0f, reverse[0]+n*CHASSIS_MOTOR_DECEL_RPM_S*0.001f);
        assert(fabsf(Wheel(0)->target_speed - expected)<1.1f);
    }
    Halted();
    /* 回绕发生在以上过程中。模拟调度延迟和同一 tick 重入。 */
    y=960; tick+=25; Frame(); Run(1);
    const int first=Wheel(0)->target_speed;
    assert(first>0 && first<=ceilf(CHASSIS_RAMP_MAX_DT_MS*CHASSIS_MOTOR_ACCEL_RPM_S*0.001f));
    Chassis_Control_Update();
    assert(Wheel(0)->target_speed==first);
}

static void TestLimit(void)
{
    const float k = 60.0f*19.0f/(PI*127.0f);
    const float side = CHASSIS_VY_MAX_MM_S*k;
    const float turn = CHASSIS_WZ_MAX_RAD_S*374.0f*k;
    x=1020; Run(500); /* 原始输入超出标定行程，仍按满杆处理 */
    CheckRpm((float[]){1.06f*side,side,-side,-side});
    StopBeforeClimb();
    yaw=960; Run(500);
    CheckRpm((float[]){1.06f*turn,turn,turn,turn});
    StopBeforeClimb();
    x=y=yaw=960; Frame();
    const float fwd = CHASSIS_VX_MAX_MM_S*k;
    const float peak = 1.06f*(fwd+side+turn);
    assert(peak>CHASSIS_MOTOR_MAX_RPM);
    for (int n=1; n<=500; ++n)
    {
        Run(1);
        const float max = fminf(CHASSIS_MOTOR_MAX_RPM,n*CHASSIS_MOTOR_ACCEL_RPM_S*0.001f);
        const float ratio = max/peak;
        CheckRpm((float[]){max,(-fwd+side+turn)*ratio,(fwd-side+turn)*ratio,(-fwd-side+turn)*ratio});
    }
    StopBeforeClimb();
}

// 模拟归一化后的轮速偏差，保留安装方向和左前轮标定。
static void Test_Bias(float lf, float rf, float lb, float rb)
{
    const float bias[] = {lf, rf, lb, rb};
    const float k = 60.0f * chassis_config.gear_ratio / (PI * chassis_config.wheel_dia_mm);

    for (int i = 0; i < 4; ++i)
    {
        test_bias[i] = (int16_t)roundf(bias[i] * k * chassis_config.wheel_dir[i] *
                                      chassis_config.wheel_scale[i]);
    }
    Run(500);
}

static void Test_Trim(void)
{
    const float k = 60.0f * 19.0f / (PI * 127.0f);
    const float fwd = CHASSIS_VX_MAX_MM_S * 0.5f * k;
    const float side = CHASSIS_VY_MAX_MM_S * 0.5f * k;
    const float turn = CHASSIS_WZ_MAX_RAD_S * 374.0f * 0.5f * k;
    const float limit = CHASSIS_TRIM_MAX_MM_S * k;
    float delta = 80.0f * k * CHASSIS_TRIM_GAIN / (1.0f + CHASSIS_TRIM_GAIN);

    // 直行注入正向旋转偏差，检查反向修正。主动转向时取消纠偏。
    y = 480;
    Test_Bias(-80, 80, -80, 80);
    CheckRpm((float[]){1.06f * (fwd + delta), -fwd + delta, fwd + delta, -fwd + delta});
    yaw = 480;
    Run(500);
    CheckRpm((float[]){1.06f * (fwd + turn), -fwd + turn, fwd + turn, -fwd + turn});

    // 横移时注入前后漂移，检查正交投影与最大修正量。
    yaw = 0;
    y = 0;
    x = 480;
    Test_Bias(80, 80, 80, 80);
    CheckRpm((float[]){1.06f * (side - delta), side + delta, -side - delta, -side + delta});
    Test_Bias(300, 300, 300, 300);
    CheckRpm((float[]){1.06f * (side - limit), side + limit, -side - limit, -side + limit});
    x = 0;
    Run(500);
    Halted();

    // 斜行时仅有沿行驶方向的滞后，不应额外转向。
    y = 450;
    x = 480;
    Test_Bias(-160, 0, 0, -160);
    CheckRpm((float[]){1.06f * 2 * side, 0, 0, -2 * side});
    d = 1;
    Frame();
    Run(1);
    Halted();
}

static void TestOverride(void)
{
    PID_t *pid = Wheel(0)->speed_pid;
    pid->kv = 0.1f;
    pid->ka = 0.01f;
    y=960; Run(500);
    assert(Wheel(0)->target_speed>4000);
    d=1; Frame(); Run(1); Halted();
    d=0; Frame(); Run(2);
    assert(Wheel(0)->target_speed>0 && Wheel(0)->target_speed<=ceilf(CHASSIS_MOTOR_ACCEL_RPM_S*0.001f));
    Run(500);
    assert(pid->feed > 0);
    silent=1; Run(RC_FRAME_TIMEOUT_MS+1U); Halted();
    assert(pid->feed == 0);
    silent=0; Frame(); Run(500);
    assert(Wheel(0)->target_speed>4000);
    assert(pid->feed > 0);
    skip=1; Run(CLIMB_WHEEL_RX_MS+1U); Halted();
    for (int i=0; i<4; ++i) { assert(!Wheel(i)->current_out); }
    assert(pid->feed == 0);
    skip=0; Run(2);
    assert(Wheel(0)->target_speed>0 && Wheel(0)->target_speed<=ceilf(CHASSIS_MOTOR_ACCEL_RPM_S*0.001f));
    Run(500); y=0; e=1; Frame(); Run(10);
    assert(Climb_GetStage()==CLIMB_IDLE && Wheel(0)->target_speed>0);
    StopBeforeClimb();
    assert(Climb_GetStage()==CLIMB_IDLE);
    e=0; Run(10); e=1; Run(10);
    assert(Climb_GetStage()==CLIMB_FRONT_SUPPORT); Halted();
    y = 90;
    Run(150);
    assert(Wheel(0)->target_speed > 0 && pid->feed == 0);
}
static void Press(void) { e=1; Run(10); e=0; Run(10); }
static int DriveStage(Climb_Stage_e s)
{
    return s==CLIMB_FRONT_ON || s==CLIMB_FORWARD || s==CLIMB_REAR_SUPPORT ||
           s==CLIMB_ADVANCE_REAR || s==CLIMB_DOWN_EDGE || s==CLIMB_DOWN_REAR_DRIVE ||
           s==CLIMB_DOWN_FRONT_DRIVE || s==CLIMB_DOWN_FRONT_OFF;
}
static void Await(Climb_Stage_e target)
{
    for (int n=0; n<45000 && Climb_GetStage()!=target; ++n)
    {
        if (Climb_GetStage()==CLIMB_FAULT) { break; }
        if (Climb_DebugCode() >= 100) { e=0; Run(120); e=1; Run(10); }
        else if (DriveStage(Climb_GetStage()))
        {
            if (!e) { e=1; Run(10); }
            Run(250); e=0; Run(150);
        }
        Run(1);
    }
    if (Climb_GetStage()!=target)
    {
        fprintf(stderr,"wanted %d, stage %d, fault %d, angle %f\n",
                target, Climb_GetStage(), Climb_GetFault(), angle[0]);
        assert(0);
    }
}

// 前后分别限速，比较各角真实行程，不能只看控制器发出的目标。
static void Test_LiftSync(int pair)
{
    const uint32_t start = tick;
    float peak = 0.0f;
    test_slow_pair = pair;
    Press();
    while (Climb_GetStage() == CLIMB_FRONT_SUPPORT)
    {
        Run(1);
        assert(tick - start < LIFT_TIMEOUT_MS);
        float low = INFINITY;
        float high = -INFINITY;
        for (int i = 0; i < 4; i++)
        {
            const float height = fabsf(angle[i]) * LIFT_MM_PER_RAD;
            low = fminf(low, height);
            high = fmaxf(high, height);
            assert(fabsf(chassis_lift_speed_mm_s[i]) <= LIFT_REAR_SPEED_MM_S);
        }
        peak = fmaxf(peak, high - low);
        assert(chassis_lift_target_mm - low <= LIFT_START_LEAD_MM + 0.001f);
        assert(peak <= LIFT_MAX_SKEW_MM);
    }

    assert(Climb_DebugCode() == 102);
    assert(Chassis_Lift_At(CLIMB_SUPPORT_MM));
    printf("pair=%d peak=%.3f mm ready=%lu ms\n", pair, peak, (unsigned long)(tick - start));
    // 到顶后的微调不能让正常的确认窗口短暂失效。
    for (int n = 0; n < (int)LIFT_SETTLE_MS; n++)
    {
        Run(1);
        assert(Chassis_Lift_At(CLIMB_SUPPORT_MM));
    }
}

static void Test_LiftJam(void)
{
    Press();
    y = 120;
    const uint32_t start = tick;
    while (fabsf(angle[0]) * LIFT_MM_PER_RAD < 100.0f)
    {
        Run(1);
        assert(tick - start < LIFT_TIMEOUT_MS);
    }
    assert(Wheel(0)->target_speed > 0);
    test_slow_pair = 1;
    test_jam = true;
    while (!Chassis_Lift_Fault())
    {
        Run(1);
        assert(tick - start < LIFT_TIMEOUT_MS);
    }
    // 左右相等时前后超差仍须报高差故障，下一拍底盘同步停止。
    assert(chassis_lift_fault == 5);
    assert(angle[0] == -angle[3] && angle[1] == -angle[2]);
    assert((fabsf(angle[1]) - fabsf(angle[0])) * LIFT_MM_PER_RAD > LIFT_MAX_SKEW_MM);
    for (int i = 0; i < 4; i++)
    {
        assert(chassis_lift_speed_mm_s[i] == 0.0f);
    }
    Run(1);
    assert(Climb_GetFault() == CLIMB_LIFT_ERROR);
    Halted();
}

// 分别检查指令和实测轮速，拒绝的按键不能排队生效。
static void Test_RiseEntry(void)
{
    const int inputs[][3] = {{0, 300, 0}, {0, -60, 0}, {60, 60, 0}, {0, 60, 60}};
    for (int i = 0; i < 4; ++i)
    {
        x = inputs[i][0];
        y = inputs[i][1];
        yaw = inputs[i][2];
        Run(200);
        Press();
        assert(Climb_GetStage() == CLIMB_IDLE);
    }

    x = 0;
    yaw = 0;
    y = 60;
    Run(200);
    motion = 5;
    Press();
    assert(Climb_GetStage() == CLIMB_IDLE);
    motion = 0;
    Test_Bias(0, 0, 80, 0);
    Press();
    assert(Climb_GetStage() == CLIMB_IDLE);
    Test_Bias(160, 160, 160, 160);
    e = 1;
    Run(20);
    Test_Bias(0, 0, 0, 0);
    assert(Climb_GetStage() == CLIMB_IDLE);
    e = 0;
    Run(10);
    Press();
    assert(Climb_GetStage() == CLIMB_FRONT_SUPPORT);
}

// 从低速直行接管，升到顶后不重置车速，预升期间不消耗越边里程。
static void Test_Approach(void)
{
    const float rpm = CLIMB_DRIVE_SPEED_MM_S * 60.0f * chassis_config.gear_ratio /
                      (PI * chassis_config.wheel_dia_mm);
    const float expected[] = {1.06f * rpm, -rpm, rpm, -rpm};
    y = 120;
    Run(200);
    CheckRpm(expected);
    e = 1;
    Frame();
    Run(1);
    assert(Climb_GetStage() == CLIMB_FRONT_SUPPORT);
    CheckRpm(expected);

    y = 960;
    x = 480;
    yaw = 480;
    const uint32_t start = tick;
    while (Climb_GetStage() == CLIMB_FRONT_SUPPORT)
    {
        Run(1);
        CheckRpm(expected);
        assert(tick - start < LIFT_TIMEOUT_MS);
    }
    assert(Climb_DebugCode() == 102);
    assert(Chassis_Lift_At(CLIMB_SUPPORT_MM));
    assert(Climb_DistanceMm() == 0.0f);
    printf("prelift=%lu ms\n", (unsigned long)(tick - start + 1));

    // 行驶中提前确认无效，停稳后仍要重新按下。后拉与横移、转向均不输出。
    e = 0;
    Run(20);
    e = 1;
    Run(20);
    y = -480;
    Run(150);
    Halted();
    assert(Climb_DebugCode() == 102);
    e = 0;
    Run(20);
    e = 1;
    Run(150);
    assert(Climb_DebugCode() == 2);
    assert(Wheel(0)->target_speed > 0);
    assert(Climb_DistanceMm() > 0 && Climb_DistanceMm() < CLIMB_FRONT_ON_MM);
    e = 0;
    Frame();
    Run(1);
    Halted();
}

static void Test_RiseHold(void)
{
    // 首次长按不能越边，到顶后仍能推杆接近台阶。
    e = 1;
    Await(CLIMB_FRONT_ON);
    Run(200);
    assert(Climb_DebugCode() == 102);
    Halted();
    y = 60;
    Run(250);
    assert(Wheel(0)->target_speed > 0);
    e = 0;
    y = 0;
    Run(CLIMB_STILL_MS / 2);
    e = 1;
    Run(200);
    assert(Climb_DebugCode() == 102);
    Halted();
    e = 0;
    Run(20);

    // 到顶后若支撑偏离目标，旧的到位状态不能放行。
    angle[0] -= 2 * LIFT_TOL_MM / LIFT_MM_PER_RAD;
    Run(10);
    assert(!Chassis_Lift_At(CLIMB_SUPPORT_MM));
    Press();
    assert(Climb_DebugCode() == 102);
    Halted();
    y = 120;
    Run(100);
    assert(Wheel(0)->target_speed > 0);
    d = 1;
    Frame();
    Run(1);
    assert(Climb_GetFault() == CLIMB_STOPPED);
    Halted();
}

// 还原安装方向和单轮补偿，检查下楼各段倒车且没有套用上楼提速。
static void Test_DownForward(void)
{
    const float k = 60.0f * chassis_config.gear_ratio / (PI * chassis_config.wheel_dia_mm);
    for (int i = 0; i < 4; i++)
    {
        const int rpm = Wheel(i)->target_speed * chassis_config.wheel_dir[i];
        assert(rpm < 0);
        assert(rpm >= -k * chassis_config.wheel_scale[i] * CLIMB_DRIVE_SPEED_MM_S);
    }
}

// 分别模拟刚达到有效位移就松键，以及持续倒车超过原两段总里程。
static void Test_DownEdge(float distance)
{
    Press();
    Await(CLIMB_DONE);
    e = 0;
    down = 1;
    StopBeforeClimb();

    // 轻点不应进入下放等待。
    Press();
    Run(CLIMB_STILL_MS + 10);
    assert(Climb_GetStage() == CLIMB_DOWN_EDGE);
    Halted();

    e = 1;
    Frame();
    const uint32_t start = tick;
    do
    {
        Run(1);
        assert(Climb_GetStage() == CLIMB_DOWN_EDGE);
        if (tick - start > 1)
        {
            Test_DownForward();
        }
        assert(tick - start < CLIMB_DRIVE_TIMEOUT_MS);
    } while (Climb_DistanceMm() < distance);
    Test_DownForward();

    // 刹停期间提前按住，不得在停稳后自动补确认。
    e = 0;
    Frame();
    Run(1);
    Halted();
    Run(CLIMB_STILL_MS / 2);
    e = 1;
    Frame();
    Run(CLIMB_STILL_MS * 2);
    assert(Climb_DebugCode() == 112);
    assert(Chassis_Lift_At(CLIMB_WHEEL_MM));
    Halted();
    e = 0;
    Frame();
    Run(CLIMB_STILL_MS * 2);
    assert(Climb_DebugCode() == 112);
    Halted();
}

// 下放和回落的每一拍都检查四个轮速目标。
static void Test_DownLift(Climb_Stage_e stage)
{
    const uint32_t start = tick;
    while (Climb_GetStage() == stage)
    {
        Run(1);
        Halted();
        assert(tick - start < LIFT_TIMEOUT_MS);
    }
    assert(Climb_GetFault() == CLIMB_OK);
}

static void Test_DownEvent(Climb_DownEvent_e event)
{
    float speed[4] = {0};
    float vx;
    const ELRS_t rc = Elrs;
    assert(Climb_Update(&rc, true, true, speed, event, &vx));
    assert(vx == 0.0f);
}

static void Test_DownVision(void)
{
    Test_DownEdge(CLIMB_PROGRESS_MM);
    assert(Climb_DownRequest() == CLIMB_REAR_CLEAR);
    Test_DownEvent(CLIMB_FRONT_CLEAR);
    assert(Climb_DebugCode() == 112);
    Test_DownEvent(CLIMB_REAR_CLEAR);
    assert(Climb_DebugCode() == 12);
    Test_DownEvent(CLIMB_REAR_LOADED);
    Test_DownLift(CLIMB_DOWN_REAR_LOWER);
    Run(150);
    assert(Climb_DownRequest() == CLIMB_REAR_LOADED);
    Test_DownEvent(CLIMB_REAR_LOADED);
    Run(100);
    assert(Climb_DebugCode() == 13);
    Halted();
    e = 1;
    Run(250);
    e = 0;
    Run(150);
    assert(Climb_DownRequest() == CLIMB_FRONT_CLEAR);
    Test_DownEvent(CLIMB_FRONT_CLEAR);
    Test_DownLift(CLIMB_DOWN_FRONT_LOWER);
    assert(Climb_DownRequest() == CLIMB_ALL_LOADED);
    Test_DownEvent(CLIMB_ALL_LOADED);
    e = 1;
    Run(250);
    e = 0;
    Run(150);
    assert(Climb_DownRequest() == CLIMB_SUPPORT_CLEAR);
    Test_DownEvent(CLIMB_SUPPORT_CLEAR);
    Test_DownLift(CLIMB_DOWN_LOWER);
    assert(Climb_GetStage() == CLIMB_DOWN_DONE);
    assert(Climb_DownRequest() == CLIMB_DOWN_NONE);
}

static void Test_DownReady(int hold)
{
    Test_DownEdge(CLIMB_DOWN_EDGE_MM + CLIMB_DOWN_REAR_DRIVE_MM + CLIMB_PROGRESS_MM);
    b_raw = 992;
    Press();
    assert(Climb_DebugCode() == 112);
    Halted();
    b_raw = 1811;
    e = 1;
    Frame();
    Run(10);
    assert(Climb_DebugCode() == 12);
    e = hold;
    Run(200);
    Halted();
    assert(fabsf(angle[1]) > fabsf(angle[0]));
    assert(fabsf(angle[2]) > fabsf(angle[3]));
    const float torque[] = {1, -2, 3, -4};
    for (int i = 0; i < 4; i++)
    {
        assert(chassis_lift_torque_nm[i] == torque[i]);
        assert(fabsf(chassis_lift_height_mm[i] - fabsf(angle[i]) * LIFT_MM_PER_RAD) <= LIFT_TOL_MM);
    }

    // 短按和长按都只确认后组下放，下一段需要重新按键。
    Test_DownLift(CLIMB_DOWN_REAR_LOWER);
    Run(CLIMB_STILL_MS * 2 + LIFT_SETTLE_MS);
    assert(Climb_DebugCode() == 113);
    assert(Chassis_Lift_AtGroups(CLIMB_WHEEL_MM, CLIMB_SUPPORT_MM));
    Halted();
    e = 0;
    Run(10);
    e = 1;
    Run(600);
    assert(Climb_DebugCode() == 13);
    Test_DownForward();
    e = 0;
    Run(150);
    assert(Climb_DebugCode() == 114);
    assert(Chassis_Lift_AtGroups(CLIMB_WHEEL_MM, CLIMB_SUPPORT_MM));
    Halted();
    Press();
    Test_DownLift(CLIMB_DOWN_FRONT_LOWER);
    assert(Climb_DebugCode() == 115);
    assert(Chassis_Lift_At(CLIMB_SUPPORT_MM));
    Run(150);
    Halted();
    e = 1;
    Run(600);
    assert(Climb_DebugCode() == 15);
    Test_DownForward();
    e = 0;
    Run(150);
    assert(Climb_DebugCode() == 116);
    assert(Chassis_Lift_At(CLIMB_SUPPORT_MM));
    Halted();
}

static void Test_DownConfirm(int hold)
{
    Test_DownReady(hold);
    Press();
    Test_DownLift(CLIMB_DOWN_LOWER);
    assert(Climb_GetStage() == CLIMB_DOWN_DONE);
    Halted();
}

// 模拟一组回缩受限，四角应等待仍伸得最长的轮组。
static void Test_DownSync(int pair, bool jam)
{
    Test_DownReady(0);
    test_slow_pair = pair;
    Press();
    const uint32_t start = tick;
    float peak = 0.0f;
    while (Climb_GetStage() == CLIMB_DOWN_LOWER && !Chassis_Lift_Fault())
    {
        Run(1);
        Halted();
        assert(tick - start < LIFT_TIMEOUT_MS);
        float low = INFINITY;
        float high = -INFINITY;
        for (int i = 0; i < 4; i++)
        {
            const float h = fabsf(angle[i]) * LIFT_MM_PER_RAD;
            low = fminf(low, h);
            high = fmaxf(high, h);
            assert(fabsf(chassis_lift_speed_mm_s[i]) <= LIFT_REAR_SPEED_MM_S);
        }
        peak = fmaxf(peak, high - low);
        assert(high - chassis_lift_target_mm <= LIFT_START_LEAD_MM + 0.001f);
        if (jam && high < CLIMB_SUPPORT_MM / 2)
        {
            test_jam = true;
        }
    }
    printf("down pair=%d jam=%d peak=%.3f mm\n", pair, jam, peak);
    if (jam)
    {
        assert(chassis_lift_fault == 5);
        assert(peak > LIFT_MAX_SKEW_MM);
        for (int i = 0; i < 4; i++)
        {
            assert(chassis_lift_speed_mm_s[i] == 0.0f);
        }
        Run(1);
        assert(Climb_GetFault() == CLIMB_LIFT_ERROR);
        Halted();
        return;
    }
    assert(peak <= LIFT_MAX_SKEW_MM);
    assert(Climb_GetStage() == CLIMB_DOWN_DONE);
    assert(Chassis_Lift_At(CLIMB_WHEEL_MM));
}

// 两版使用相同的按键时序，在估算位移达到参考值的首拍松键。
static unsigned Test_DriveTime(float distance)
{
    const float k = 60.0f * chassis_config.gear_ratio / (PI * chassis_config.wheel_dia_mm);
    const uint32_t start = tick;
    float speed, peak = 0;

    e = 1;
    Frame();
    if (CLIMB_STEP_CONFIRM)
    {
        // 确认当拍保留上一段里程，下一拍才开始本段积分。
        Run(1);
    }

    do
    {
        Run(1);
        speed = Wheel(2)->target_speed / k;
        peak = fmaxf(peak, speed);
        assert(tick - start < CLIMB_DRIVE_TIMEOUT_MS);
        assert(Climb_GetFault() == CLIMB_OK);
    } while (Climb_DistanceMm() < distance);

    printf("stage=%d drive=%lu ms peak=%.1f end=%.1f mm/s\n",
           Climb_GetStage(), (unsigned long)(tick - start), peak, speed);
    assert(fabsf(peak - CLIMB_UP_CRUISE_MM_S) < 1.0f);
    assert(fabsf(speed - CLIMB_DRIVE_SPEED_MM_S) < 1.0f);

    e = 0;
    Frame();
    Run(1);
    Halted();
    return tick - start - 1;
}

static void Test_Ascent(void)
{
    const Climb_Stage_e stages[] = {CLIMB_FRONT_ON, CLIMB_FORWARD,
                                    CLIMB_REAR_SUPPORT, CLIMB_ADVANCE_REAR};
    const float distances[] = {CLIMB_FRONT_ON_MM, CLIMB_FORWARD_MM,
                               CLIMB_REAR_SUPPORT_MM, CLIMB_ADVANCE_REAR_MM};
    const uint32_t start = tick;
    unsigned drive = 0;

    Press();
    for (int i = 0; i < 4; ++i)
    {
        Await(stages[i]);
        if (i == 0)
        {
            assert(Climb_DebugCode() == 102);
            printf("ready=%lu ms\n", (unsigned long)(tick - start));
        }
        if (CLIMB_STEP_CONFIRM)
        {
            // 逐段模式先松开上一次确认键，抓边结束后等车轮停稳。
            e = 0;
            Frame();
            Run(CLIMB_STILL_MS + 2);
        }
        drive += Test_DriveTime(distances[i]);
        Run(CLIMB_STILL_MS + 2);
        assert(Climb_GetStage() != stages[i]);
    }
    assert(Climb_GetStage() == CLIMB_DONE);
    printf("ascent=%lu ms drive=%u ms\n", (unsigned long)(tick - start), drive);
}

#define IS(x) (strcmp(argv[1], (x)) == 0)
int main(int argc, char **argv)
{
    assert(argc==2);
    PID_User_Init();
    DJI_Motor_Init();
    Climb_Init();
    RC_Receive();
    if (IS("trim")) { b_raw=172; y=-9; x=-8; skip=1; }
    if (IS("boot")) { e=1; }
    Run(200);
    assert(Climb_GetStage()==CLIMB_IDLE);
    e=0; Run(10);
    if (IS("pi"))
    {
        Test_SpeedPI();
    }
    else if (IS("ramp")) { TestRamp(); }
    else if (IS("limit")) { TestLimit(); }
    else if (IS("override")) { TestOverride(); }
    else if (IS("trim"))
    {
        /* 实车记录：CH3/4 偏 -9/-8，CAN2 左前 ID4 无反馈。 */
        assert(!Wheel(0)->first_receive && Wheel(1)->first_receive);
        Halted();
        y=300; Run(20); Halted();
        for (int i=0; i<4; ++i) { assert(!Wheel(i)->current_out); }
        skip=0; Run(30); assert(Wheel(0)->target_speed > 0);  /* 恢复反馈后立即恢复手动 */
        y=-9; Run(30); Halted();
        assert(!Elrs.left_y && !Elrs.left_x);
        y=300; Run(20); assert(Wheel(0)->target_speed>0);
        y=-9; Run(30); Halted();
        x=0;
        for (int sign=-1; sign<=1; sign+=2)
        {
            d=1; Run(20); Halted();
            y=sign*17; d=0; Run(30); assert(sign*Wheel(0)->target_speed > 0);
            y=sign*300; Run(20); assert(sign*Wheel(0)->target_speed > 0);
            y=sign*16; Run(30); Halted();
            y=sign*17; Run(20); assert(sign*Wheel(0)->target_speed>0);
            y=sign*16; Run(20); Halted();
        }
        skip=2; Run(80); y=300; Run(30); Halted();
        skip=0; Run(30); assert(Wheel(0)->target_speed > 0);
        y=-8; Run(30); y=300; Run(20); assert(Wheel(0)->target_speed>0);
    }
    else if (IS("deviation"))
    {
        Test_Trim();
    }
    else if (IS("switches"))
    {
        b_raw=172; Run(10);
        assert(Elrs.ch[5]==-100 && Elrs.B==-100 && Elrs.ch[6]==-100 && Elrs.C==-100);
        assert(Elrs.ch[7]==-100 && Elrs.D==-100 && Elrs.ch[8]==-100 && Elrs.E==-100);
        Press(); assert(Climb_GetStage()==CLIMB_IDLE);
        b_raw=992; down=1; Run(10); assert(Elrs.B==0 && Elrs.C==0);
        down=0; e=1; Run(10); assert(Elrs.E==100 && Climb_GetStage()==CLIMB_IDLE);
        b_raw=1811; Run(30); assert(Elrs.B==100 && Climb_GetStage()==CLIMB_IDLE);
        e=0; c_high=1; Run(10); assert(Elrs.C==100);
        Press(); assert(Climb_GetStage()==CLIMB_IDLE);
        c_high=0; Run(10); assert(Climb_GetStage()==CLIMB_IDLE);
        d=1; e=1; Run(10); assert(Elrs.D==100 && Climb_GetStage()==CLIMB_IDLE);
        d=0; Run(20); assert(Elrs.D==-100 && Climb_GetStage()==CLIMB_IDLE);
        e=0; Run(10); e=1; Run(10);
        assert(Climb_GetStage()==CLIMB_FRONT_SUPPORT);
        if (CLIMB_STEP_CONFIRM)
        {
            Await(CLIMB_FRONT_ON); Run(200); Halted(); assert(Climb_DebugCode()==102);
            e=0; Run(20); assert(Elrs.E==-100);
            b_raw=992; Press(); Halted(); assert(Climb_DebugCode()==102);
            b_raw=1811; Run(10); e=1; Run(300);
            assert(Wheel(0)->target_speed>0);
            e=0; Run(10); Halted(); Run(150); assert(Climb_DebugCode()==103);
            down=1; Run(20); assert(Elrs.C==0 && Climb_DebugCode()==103);
        }
    }
    else if (IS("crc"))
    {
        corrupt=1; e=1; Run(150); Halted();
        assert(Climb_GetStage()==CLIMB_IDLE);
        corrupt=0; Run(50);
        assert(Climb_GetStage()==CLIMB_IDLE);
    }
    else if (IS("boot"))
    {
        d=1; Press(); assert(Climb_GetStage()==CLIMB_IDLE);
        d=0; Run(10); y=300; Run(20); assert(Wheel(0)->target_speed>0);
        silent=1; Run(110); Halted();
        silent=0; Run(20); assert(Wheel(0)->target_speed > 0);
        y=0; Run(150);
        down=1; Press(); assert(Climb_GetStage()==CLIMB_DOWN_EDGE);
        down=0; d=1; Run(20); assert(Climb_GetFault()==CLIMB_STOPPED);
    }
    else if (IS("interlock"))
    {
        d_mid=1; y=300; Run(20); Halted();
        d_mid=0; Run(20); assert(Wheel(0)->target_speed > 0);
        y=0; Run(150);
        e_mid=1; Run(10); e_mid=0; e=1; Run(30);
        assert(Climb_GetStage()==CLIMB_IDLE);
        e=0; Run(10); e=1; Run(6); d=1; Run(150);
        assert(Climb_GetFault()==CLIMB_STOPPED);
        d=0; Run(20); e=0; Run(150);
        assert(Climb_GetFault()==CLIMB_STOPPED);
        d=1; Run(20); d=0; Run(150);
        assert(Climb_GetStage()==CLIMB_IDLE); Halted();
    }
    else if (IS("slow_front"))
    {
        Test_LiftSync(1);
    }
    else if (IS("slow_rear"))
    {
        Test_LiftSync(2);
    }
    else if (IS("lift_jam"))
    {
        Test_LiftJam();
    }
    else if (IS("rise_entry"))
    {
        Test_RiseEntry();
    }
    else if (IS("approach"))
    {
        Test_Approach();
    }
    else if (IS("rise_hold"))
    {
        Test_RiseHold();
    }
    else if (IS("down_confirm") || IS("down_hold"))
    {
        Test_DownConfirm(IS("down_hold"));
    }
    else if (IS("down_front") || IS("down_rear") || IS("down_jam"))
    {
        Test_DownSync(IS("down_rear") ? 2 : 1, IS("down_jam"));
    }
    else if (IS("down_vision"))
    {
        Test_DownVision();
    }
    else if (IS("down_stop"))
    {
        Test_DownEdge(CLIMB_PROGRESS_MM);
        d = 1;
        e = 1;
        Frame();
        Run(1);
        assert(Climb_GetFault() == CLIMB_STOPPED);
        assert(Chassis_Lift_At(CLIMB_WHEEL_MM));
        Halted();
    }
    else if (IS("ascent"))
    {
        Test_Ascent();
    }
    else if (IS("latch"))
    {
        y=300; Run(40); assert(Wheel(0)->target_speed>0);
        d=1; Run(250); Halted();
        d=0; Run(100); assert(Wheel(0)->target_speed > 0);
        y=0; Run(20); y=300; Run(20); assert(Wheel(0)->target_speed>0);
        StopBeforeClimb();
        e=1; Run(6); e=0; d=1; Run(10);
        assert(Climb_GetFault()==CLIMB_STOPPED);
        silent=1; d=0; Run(150); silent=0; Run(150);
        assert(Climb_GetFault()==CLIMB_STOPPED);
        d=1; Run(120); assert(Climb_GetFault()==CLIMB_STOPPED);
        d=0; Run(120); assert(Climb_GetStage()==CLIMB_IDLE); Halted();
    }
    else if (IS("reset"))
    {
        e=1; Run(6); e=0; d=1; Run(10);
        assert(Climb_GetFault()==CLIMB_STOPPED);
        Run(150); Halted(); assert(Climb_GetFault()==CLIMB_STOPPED);
        d=0; Run(150);
        assert(Climb_GetStage()==CLIMB_IDLE && !Chassis_Lift_Fault());
        Press(); assert(Climb_GetStage()==CLIMB_FRONT_SUPPORT);
    }
    else
    {
        Press();
        Run(600);
        y = 500;
        Run(20);
        assert(Wheel(0)->target_speed > 0);
        y = 0;
        Frame();
        Run(1);
        Halted();
        assert(Climb_GetStage()==CLIMB_FRONT_SUPPORT);
        if (IS("stop"))
        {
            // 边走边升时停止，轮速指令当拍归零。
            y = 120;
            Run(100);
            assert(Wheel(0)->target_speed > 0);
            d = 1;
            Frame();
            Run(1);
            Halted();
            assert(Climb_GetFault() == CLIMB_STOPPED);
            Run(200); d=0; Run(10);
            assert(Climb_GetStage()==CLIMB_FAULT);
            for (int i=0; i<4; ++i) { assert(!rate[i]); }
        }
        else if (IS("liftfault"))
        {
            lift_error=1; Run(30); assert(Climb_GetFault()==CLIMB_LIFT_ERROR);
            lift_error=0; d=1; Run(150); d=0; Run(50); assert(Climb_GetStage()==CLIMB_FAULT);
        }
        else
        {
            Await(CLIMB_FRONT_ON);
            if (CLIMB_STEP_CONFIRM)
            {
                assert(Climb_DebugCode()==102);
                Run(200); Halted();
                if (IS("tap"))
                {
                    Press(); Run(150); Halted(); assert(Climb_DebugCode()==102);
                }
                e=1; Run(10);
            }
            else { e=1; Run(10); }
            Run(150); assert(Wheel(0)->target_speed > 0);
            if (IS("early") || IS("tap"))
            {
                Run(200); e=0; Run(10); Halted(); Run(150);
                assert(Climb_DebugCode()==103);
                assert(Climb_DistanceMm()>10 && Climb_DistanceMm()<CLIMB_FRONT_ON_MM);
                Run(250); assert(Climb_DebugCode()==103);
            }
            else if (IS("cycle"))
            {
                Await(CLIMB_FORWARD);
                assert(fabsf(angle[0])<0.05f && fabsf(angle[1])>11.0f);
                if (!CLIMB_STEP_CONFIRM) { y=350; }
                Await(CLIMB_DONE); e=0; Run(50);
                if (CLIMB_STEP_CONFIRM) { Halted(); } else { assert(Wheel(0)->target_speed > 0); }
                y=0; Run(20); y=300; Run(20); assert(Wheel(0)->target_speed>0);
                StopBeforeClimb();
                down=1; e=1; Run(10); Await(CLIMB_DOWN_REAR_LOWER);
                Await(CLIMB_DOWN_DONE); Halted();
                for (int i=0; i<4; i++) { assert(fabsf(angle[i])<0.05f); }
            }
            else if (IS("brake"))
            {
                for (int i=0; i<2000 && Wheel(0)->target_speed; i++) { Run(1); }
                Halted();
                motion=5; Run(120); assert(Climb_GetFault()==CLIMB_BACKSLIDE);
            }
            else if (IS("spin")) { motion=4; Run(800); assert(Climb_GetFault()==CLIMB_NO_PROGRESS); }
            else if (IS("uart"))
            {
                HAL_UART_ErrorCallback(&huart7);
                RC_Receive(); Frame(); Run(1); assert(Climb_GetFault()==CLIMB_RC_LOST);
            }
            else if (IS("drive_stop"))
            {
                y=300; d=1; Run(10); assert(Climb_GetFault()==CLIMB_STOPPED);
                d=0; Run(200); Halted();
            }
            else if (IS("offline")) { silent=1; Run(110); assert(Climb_GetFault()==CLIMB_RC_LOST); }
            else if (IS("stale"))
            {
                skip=2; Run(60); assert(Climb_GetFault()==CLIMB_WHEEL_LOST);
                for (int i=0; i<4; i++) { assert(!Wheel(i)->current_out); }
            }
            else if (IS("blocked")) { motion=1; Run(800); assert(Climb_GetFault()==CLIMB_NO_PROGRESS); }
            else if (IS("reverse")) { motion=2; Run(400); assert(Climb_GetFault()==CLIMB_BACKSLIDE); }
            else if (IS("timeout")) { motion=3; Run(6700); assert(Climb_GetFault()==CLIMB_TIMEOUT); }
            else if (IS("delay")) { tick+=40; Run(1); assert(Climb_GetFault()==CLIMB_CONTROL_GAP); }
            else { assert(0); }
        }
        Halted();
    }
    printf("%s PASS\n", argv[1]);
}
