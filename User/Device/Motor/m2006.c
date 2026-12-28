#include "m2006.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "bsp_can.h"
#include "pid.h"
#include "Motor_config.h"

/*
 * M2006 + C610、M3508 + C620 共用设备层：
 *   - CAN 接收中断只把已配置的夹爪反馈帧压入环形队列，协议解析放在 1 kHz 任务里；
 *   - 发送按 0x200（ID 1~4）/0x1FF（ID 5~8）组帧，一帧带 4 台电机；
 *   - 反馈超时、未使能、无反馈时强制 0 电流；
 *   - 输出轴单位统一为 rev / rad / rad/s / A / N·m，减速比换算在驱动内完成。
 */

/*============================== C610/C620 协议常量 ==============================*/
#define M2006_CTRL_ID_1_4               0x200U                  //ID1~4 控制帧标识符
#define M2006_CTRL_ID_5_8               0x1FFU                  //ID5~8 控制帧标识符
#define M2006_FEEDBACK_FIRST            0x201U                  //最小反馈标识符
#define M2006_FEEDBACK_LAST             0x208U                  //最大反馈标识符
#define M2006_FEEDBACK_BASE             0x200U                  //反馈标识符减去该值得到电调 ID

#define M2006_ENCODER_COUNTS_PER_REV    8192.0f                 //转子一圈编码器计数
#define M2006_COUNTS_HALF               (M2006_ENCODER_COUNTS_PER_REV * 0.5f)
#define M2006_PI                        3.14159265358979323846f
#define M2006_TWO_PI                    (2.0f * M2006_PI)
#define M2006_RPM_TO_RAD_PER_S          (M2006_TWO_PI / 60.0f)

#define M2006_RX_QUEUE_SIZE             16U                     //每路总线反馈环形队列深度，需为 2 的幂
#define M2006_RX_QUEUE_MASK             (M2006_RX_QUEUE_SIZE - 1U)

_Static_assert((M2006_RX_QUEUE_SIZE & (M2006_RX_QUEUE_SIZE - 1U)) == 0U,
               "M2006_RX_QUEUE_SIZE must be a power of two");

/*============================== 内部配置与运行对象 ==============================*/
typedef struct
{
    uint8_t esc_id;                             //电调 ID，1~8
    int8_t direction;                           //+1/-1，统一用户坐标方向
    float gear_ratio;                           //减速比
    float torque_const_nm_per_a;                //输出轴转矩常数，N·m/A
    float mm_per_output_rev;                    //输出轴每圈直线位移，mm/rev；0 表示不用 mm 接口
    uint8_t esc_type;                           //0=C610，1=C620
    float current_limit_a;                      //电流限幅，A
    float speed_limit_rad_s;                    //速度限幅，rad/s
    float positive_position_limit_rad_s;        //位置模式正向速度上限，rad/s
    bool position_limit_enabled;                //位置软限位开关
    float position_min_rev;                     //位置下限，rev
    float position_max_rev;                     //位置上限，rev
    float position_deadband_rev;                //位置环死区，rev
    float angle_deadband_rad;                   //角度环死区，rad

    float speed_kp;                             //速度环比例
    float speed_ki;                             //速度环积分（每 1 ms）
    float speed_kd;                             //速度环微分（每 1 ms）
    float position_kp;                          //位置环比例
    float position_ki;                          //位置环积分（每 1 ms）
    float position_kd;                          //位置环微分（每 1 ms）
    float angle_kp;                             //角度环比例
    float angle_ki;                             //角度环积分（每 1 ms）
    float angle_kd;                             //角度环微分（每 1 ms）

    uint32_t offline_timeout_ms;                //反馈超时，ms
    M2006_Mode_e default_mode;                  //上电默认模式
    bool start_enabled;                         //上电是否使能
} M2006_Config_t;

typedef struct
{
    M2006_Config_t cfg;
    bool present;
    bool online;
    bool enabled;
    bool has_feedback;

    uint16_t raw_angle;                         //原始机械角度，0~8191
    int16_t raw_speed_rpm;                      //原始转子转速，rpm
    int16_t raw_current;                        //原始转矩电流
    uint8_t raw_temperature;                    //电调温度，°C
    uint32_t last_rx_ms;                        //最近反馈时间戳，ms
    uint32_t rx_count;                          //累计有效反馈帧数
    uint32_t error_count;                       //累计离线/解析错误次数

    int32_t total_counts;                       //多圈累计计数
    uint16_t last_angle;                        //上一帧机械角度
    int32_t zero_counts;                        //零点计数
    bool unwrap_initialized;                    //多圈展开是否已初始化

    float position_rev;                         //输出轴多圈位置，rev
    float angle_rad;                            //输出轴单圈角度，rad
    float speed_rad_s;                          //输出轴角速度，rad/s
    float current_a;                            //输出轴转矩电流，A
    float temperature_c;                        //温度，°C
    bool temperature_valid;                     //温度字段是否有效

    M2006_Mode_e mode;                          //当前控制模式
    float target;                               //当前目标
    float angle_target_cont_rad;                //角度环内部连续目标，rad
    float speed_setpoint;                       //位置/角度环输出的速度设定，rad/s
    float current_command_a;                    //本周期电流指令，A
    int16_t current_command_raw;                //本周期原始电流指令

    float position_speed_scale;                 //符号指定倍率生效的运动方向，绝对值为倍率
    PID_t speed_pid;                            //速度环
    PID_t position_pid;                         //位置环
    PID_t angle_pid;                            //角度环
} M2006_Motor_t;

typedef struct
{
    bool initialized;
    BSP_CAN_Bus_e can_bus;
    uint8_t motor_count;
    M2006_Motor_t motors[M2006_MAX_MOTORS];     //下标 = esc_id - 1

    uint8_t tx_div;
    volatile BSP_CAN_Frame_t rx_queue[M2006_RX_QUEUE_SIZE]; //中断写入、任务读出
    volatile uint32_t rx_ms[M2006_RX_QUEUE_SIZE]; //按到达时刻计算离线时间，积压帧不刷新时间戳
    volatile uint8_t rx_head;                   //中断写
    volatile uint8_t rx_tail;                   //任务写
    volatile uint32_t rx_overflow;              //队列满丢弃计数

    uint32_t tx_count;
    uint32_t tx_error_count;
} M2006_Bus_t;

static M2006_Bus_t s_m2006_bus;
static const M2006_Hardware_t s_m2006_hardware[] = M2006_MOTOR_TABLE;

_Static_assert((sizeof(s_m2006_hardware) / sizeof(s_m2006_hardware[0])) >= 1U,
               "M2006_MOTOR_TABLE must contain at least one motor");
_Static_assert((sizeof(s_m2006_hardware) / sizeof(s_m2006_hardware[0])) <= M2006_MAX_MOTORS,
               "M2006_MOTOR_TABLE supports at most 8 motors");
_Static_assert((M2006_ESC_TYPE <= 1U), "M2006_ESC_TYPE must be 0 (C610) or 1 (C620)");
_Static_assert((M2006_CAN_BUS_INDEX < (uint8_t)BSP_CAN_BUS_COUNT),
               "M2006_CAN_BUS_INDEX must be 0..2");
_Static_assert((M2006_GEAR_RATIO > 0.0f), "M2006_GEAR_RATIO must be positive");
_Static_assert((M2006_OFFLINE_TIMEOUT_MS > 0U), "M2006_OFFLINE_TIMEOUT_MS must be positive");

static void M2006_ResetControl(M2006_Motor_t *motor, bool follow_current);

/*============================== 通用小工具 ==============================*/
static float M2006_Clamp(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }
    if (value < min_value)
    {
        return min_value;
    }
    return value;
}

static float M2006_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

/* 避免引入 libm：先按整圈截断，再做一次 ±pi 修正；输入上限 1e9，不会长时间循环。 */
static float M2006_WrapPi(float angle)
{
    const int32_t turns = (int32_t)(angle / M2006_TWO_PI);

    angle -= (float)turns * M2006_TWO_PI;

    if (angle > M2006_PI)
    {
        angle -= M2006_TWO_PI;
    }
    else if (angle < -M2006_PI)
    {
        angle += M2006_TWO_PI;
    }

    return angle;
}

static bool M2006_IsFinite(float value)
{
    return (value == value) && (value <= 1.0e9f) && (value >= -1.0e9f);
}

static float M2006_RawPerAmp(uint8_t esc_type)
{
    /* C610：10000 对应 10 A；C620：16384 对应 20 A。 */
    return (esc_type == 1U) ? 819.2f : 1000.0f;
}

static int16_t M2006_RawCurrentMax(uint8_t esc_type)
{
    return (esc_type == 1U) ? (int16_t)M3508_OUTPUT_MAX : (int16_t)M2006_OUTPUT_MAX;
}

static M2006_Motor_t *M2006_FindMotor(uint8_t esc_id)
{
    if ((esc_id < 1U) || (esc_id > M2006_MAX_MOTORS))
    {
        return NULL;
    }

    if (!s_m2006_bus.motors[esc_id - 1U].present)
    {
        return NULL;
    }

    return &s_m2006_bus.motors[esc_id - 1U];
}

/*============================== 反馈换算与多圈展开 ==============================*/
static float M2006_CountsToRev(const M2006_Motor_t *motor, int32_t counts)
{
    return ((float)counts / M2006_ENCODER_COUNTS_PER_REV) / motor->cfg.gear_ratio;
}

static void M2006_UpdateDerived(M2006_Motor_t *motor)
{
    const float direction = (float)motor->cfg.direction;
    const int32_t counts = motor->total_counts - motor->zero_counts;

    motor->position_rev = M2006_CountsToRev(motor, counts) * direction;
    motor->angle_rad = M2006_WrapPi(motor->position_rev * M2006_TWO_PI);
    motor->speed_rad_s = ((float)motor->raw_speed_rpm * M2006_RPM_TO_RAD_PER_S /
                          motor->cfg.gear_ratio) * direction;
    motor->current_a = ((float)motor->raw_current /
                        M2006_RawPerAmp(motor->cfg.esc_type)) * direction;
    motor->temperature_c = motor->temperature_valid ? (float)motor->raw_temperature : 0.0f;
}

static void M2006_ParseFeedback(M2006_Motor_t *motor, const uint8_t data[8], uint32_t now_ms)
{
    const uint16_t raw_angle = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    const int16_t raw_speed = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    const int16_t raw_current = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    const bool was_online = motor->online;

    motor->raw_angle = raw_angle;
    motor->raw_speed_rpm = raw_speed;
    motor->raw_current = raw_current;
    motor->raw_temperature = data[6];
    /* C610 的 data[6] 是保留字节，只有 C620 才是温度。 */
    motor->temperature_valid = (motor->cfg.esc_type != 0U);

    if (!motor->unwrap_initialized)
    {
        /* M2006 没有绝对编码器，第一帧把当前位置作为临时零点。 */
        motor->total_counts = 0;
        motor->last_angle = raw_angle;
        motor->unwrap_initialized = true;
    }
    else
    {
        int32_t delta = (int32_t)raw_angle - (int32_t)motor->last_angle;

        if (delta > (int32_t)M2006_COUNTS_HALF)
        {
            delta -= (int32_t)M2006_ENCODER_COUNTS_PER_REV;
        }
        else if (delta < -(int32_t)M2006_COUNTS_HALF)
        {
            delta += (int32_t)M2006_ENCODER_COUNTS_PER_REV;
        }

        motor->total_counts += delta;
        motor->last_angle = raw_angle;
    }

    motor->last_rx_ms = now_ms;
    motor->rx_count++;
    motor->online = true;
    motor->has_feedback = true;

    M2006_UpdateDerived(motor);

    if (!was_online)
    {
        /* 首次上电或掉线恢复：清控制器，但保留应用已经下发的目标。 */
        M2006_ResetControl(motor, false);
    }
}

/*============================== 控制状态 ==============================*/
static void M2006_ResetControl(M2006_Motor_t *motor, bool follow_current)
{
    PID_Clear(&motor->speed_pid);
    PID_Clear(&motor->position_pid);
    PID_Clear(&motor->angle_pid);

    motor->speed_setpoint = 0.0f;
    motor->current_command_a = 0.0f;
    motor->current_command_raw = 0;

    if (!follow_current)
    {
        return;
    }

    motor->position_speed_scale = 1.0f;
    switch (motor->mode)
    {
        case M2006_MODE_SPEED:
            motor->target = motor->speed_rad_s;
            break;

        case M2006_MODE_POSITION:
            motor->target = motor->position_rev;
            break;

        case M2006_MODE_ANGLE:
            motor->target = motor->angle_rad;
            motor->angle_target_cont_rad = motor->position_rev * M2006_TWO_PI;
            break;

        case M2006_MODE_CURRENT:
        default:
            motor->target = 0.0f;
            break;
    }
}

static void M2006_SwitchMode(M2006_Motor_t *motor, M2006_Mode_e mode)
{
    if (motor->mode == mode)
    {
        return;
    }

    motor->mode = mode;
    M2006_ResetControl(motor, true);
}

/*============================== 控制运算 ==============================*/
static void M2006_ComputeControl(M2006_Motor_t *motor)
{
    float current = 0.0f;

    if ((!motor->enabled) || (!motor->online))
    {
        motor->speed_setpoint = 0.0f;
        motor->current_command_a = 0.0f;
        motor->current_command_raw = 0;
        return;
    }

    switch (motor->mode)
    {
        case M2006_MODE_CURRENT:
            motor->speed_setpoint = 0.0f;
            current = motor->target;
            break;

        case M2006_MODE_SPEED:
            motor->speed_setpoint = M2006_Clamp(motor->target,
                                                -motor->cfg.speed_limit_rad_s,
                                                motor->cfg.speed_limit_rad_s);
            current = PID_Calc(&motor->speed_pid, motor->speed_setpoint, motor->speed_rad_s);
            if (motor->cfg.esc_id == M3508_EXTENSION_ID)
            {
                current = M2006_Clamp(current, -M3508_SEEK_CURRENT_LIMIT_A, M3508_SEEK_CURRENT_LIMIT_A);
            }
            break;

        case M2006_MODE_POSITION:
        {
            float target = motor->target;

            if (motor->cfg.position_limit_enabled)
            {
                target = M2006_Clamp(target, motor->cfg.position_min_rev, motor->cfg.position_max_rev);
            }

            if (M2006_Abs(target - motor->position_rev) <= motor->cfg.position_deadband_rev)
            {
                motor->speed_setpoint = 0.0f;
                if (motor->position_speed_scale < 0.0f) { motor->position_speed_scale = 1.0f; }
                PID_Clear(&motor->position_pid);
            }
            else
            {
                float speed = PID_Calc(&motor->position_pid, target, motor->position_rev);
                if (speed * motor->position_speed_scale > 0.0f) { speed *= M2006_Abs(motor->position_speed_scale); }
                if (motor->cfg.esc_id == M3508_EXTENSION_ID && motor->position_speed_scale > 1.0f && target > motor->position_rev)
                {
                    /* 按剩余转角制动，起步比例项已达限流时不积累额外推力。 */
                    const float remaining = (target - motor->position_rev) * M2006_TWO_PI;
                    speed = fminf(speed, sqrtf(2.0f * M3508_FORWARD_DECEL_RAD_S2 * remaining));
                    if ((speed - motor->speed_rad_s) * motor->cfg.speed_kp >= motor->cfg.current_limit_a)
                    {
                        motor->speed_pid.iout = 0.0f;
                    }
                }
                motor->speed_setpoint = M2006_Clamp(speed, -motor->cfg.speed_limit_rad_s,
                                                    motor->cfg.positive_position_limit_rad_s);
            }

            current = PID_Calc(&motor->speed_pid, motor->speed_setpoint, motor->speed_rad_s);
            break;
        }

        case M2006_MODE_ANGLE:
        {
            /* 角度环用连续多圈角度做测量，跨 ±pi 时不会产生虚假速度尖峰。 */
            const float measurement = motor->position_rev * M2006_TWO_PI;

            if (M2006_Abs(motor->angle_target_cont_rad - measurement) <= motor->cfg.angle_deadband_rad)
            {
                motor->speed_setpoint = 0.0f;
                PID_Clear(&motor->angle_pid);
            }
            else
            {
                motor->speed_setpoint = PID_Calc(&motor->angle_pid,
                                                 motor->angle_target_cont_rad,
                                                 measurement);
            }

            motor->speed_setpoint = M2006_Clamp(motor->speed_setpoint,
                                                -motor->cfg.speed_limit_rad_s,
                                                motor->cfg.speed_limit_rad_s);
            current = PID_Calc(&motor->speed_pid, motor->speed_setpoint, motor->speed_rad_s);
            break;
        }

        default:
            current = 0.0f;
            break;
    }

    current = M2006_Clamp(current, -motor->cfg.current_limit_a, motor->cfg.current_limit_a);

    {
        const float raw_limit = (float)M2006_RawCurrentMax(motor->cfg.esc_type);
        float raw = current * M2006_RawPerAmp(motor->cfg.esc_type) * (float)motor->cfg.direction;

        raw = M2006_Clamp(raw, -raw_limit, raw_limit);
        motor->current_command_a = current;
        motor->current_command_raw = (int16_t)((raw >= 0.0f) ? (raw + 0.5f) : (raw - 0.5f));
    }
}

/*============================== CAN 组帧与接收 ==============================*/
static void M2006_WriteCommand(uint16_t raw, uint8_t data[8], uint8_t slot)
{
    data[slot * 2U] = (uint8_t)(raw >> 8);
    data[(slot * 2U) + 1U] = (uint8_t)(raw & 0xFFU);
}

static void M2006_SendFrames(const int16_t wheels[4])
{
    for (uint8_t group = 0U; group < 2U; group++)
    {
        uint8_t data[8] = {0};
        bool any_motor = false;

        for (uint8_t slot = 0U; slot < 4U; slot++)
        {
            const uint8_t esc_id = (uint8_t)((group * 4U) + slot + 1U);
            const M2006_Motor_t *motor = &s_m2006_bus.motors[esc_id - 1U];

            if (motor->present)
            {
                M2006_WriteCommand((uint16_t)motor->current_command_raw, data, slot);
            }
            else if (wheels && esc_id >= 4U && esc_id <= 7U)
            {
                M2006_WriteCommand((uint16_t)wheels[esc_id - 4U], data, slot);
            }
            else { continue; }
            any_motor = true;
        }

        if (!any_motor)
        {
            continue;
        }

        {
            BSP_CAN_Frame_t frame;

            memset(&frame, 0, sizeof(frame));
            frame.id = (group == 0U) ? M2006_CTRL_ID_1_4 : M2006_CTRL_ID_5_8;
            frame.length = 8U;
            memcpy(frame.data, data, sizeof(data));

            if (BSP_CAN_Send(s_m2006_bus.can_bus, &frame) == BSP_CAN_OK)
            {
                s_m2006_bus.tx_count++;
            }
            else
            {
                s_m2006_bus.tx_error_count++;
            }
        }
    }
}

static void M2006_RxCallback(BSP_CAN_Bus_e can_bus, const BSP_CAN_Frame_t *frame)
{
    uint8_t head;
    uint8_t next;

    if ((frame == NULL) || (frame->length != 8U) || (!s_m2006_bus.initialized))
    {
        return;
    }

    if (can_bus != s_m2006_bus.can_bus)
    {
        return;
    }

    if ((frame->id < M2006_FEEDBACK_FIRST) || (frame->id > M2006_FEEDBACK_LAST))
    {
        return;
    }

    /* 四轮反馈由 DJI_Motor_CAN_RxCallback 接收，不占用夹爪队列。 */
    if (!M2006_FindMotor((uint8_t)(frame->id - M2006_FEEDBACK_BASE))) { return; }
    head = s_m2006_bus.rx_head;
    next = (uint8_t)((head + 1U) & M2006_RX_QUEUE_MASK);

    if (next == s_m2006_bus.rx_tail)
    {
        s_m2006_bus.rx_overflow++;
        return;
    }

    s_m2006_bus.rx_queue[head] = *frame;
    s_m2006_bus.rx_ms[head] = HAL_GetTick();
    s_m2006_bus.rx_head = next;
}

static void M2006_PollQueue(void)
{
    while (s_m2006_bus.rx_tail != s_m2006_bus.rx_head)
    {
        BSP_CAN_Frame_t frame = s_m2006_bus.rx_queue[s_m2006_bus.rx_tail];
        const uint32_t rx_ms = s_m2006_bus.rx_ms[s_m2006_bus.rx_tail];
        const uint8_t esc_id = (uint8_t)(frame.id - M2006_FEEDBACK_BASE);
        s_m2006_bus.rx_tail = (uint8_t)((s_m2006_bus.rx_tail + 1U) & M2006_RX_QUEUE_MASK);
        M2006_ParseFeedback(&s_m2006_bus.motors[esc_id - 1U], frame.data, rx_ms);
    }
}

static void M2006_UpdateOnline(uint32_t now_ms)
{
    for (uint8_t index = 0U; index < M2006_MAX_MOTORS; index++)
    {
        M2006_Motor_t *motor = &s_m2006_bus.motors[index];

        if (!motor->present)
        {
            continue;
        }

        if (!motor->has_feedback)
        {
            motor->online = false;
            continue;
        }

        if ((uint32_t)(now_ms - motor->last_rx_ms) > motor->cfg.offline_timeout_ms)
        {
            if (motor->online)
            {
                motor->online = false;
                motor->error_count++;
                M2006_ResetControl(motor, true);
            }
        }
        else
        {
            motor->online = true;
        }
    }
}

/*============================== 配置与初始化 ==============================*/
static bool M2006_BuildConfig(M2006_Config_t *cfg, const M2006_Hardware_t *hardware)
{
    memset(cfg, 0, sizeof(*cfg));

    cfg->esc_id                = hardware->esc_id;
    cfg->direction             = hardware->direction;
    cfg->gear_ratio            = M2006_GEAR_RATIO;
    cfg->torque_const_nm_per_a = M2006_TORQUE_CONST_NM_PER_A;
    cfg->esc_type              = (uint8_t)M2006_ESC_TYPE;
    cfg->offline_timeout_ms    = M2006_OFFLINE_TIMEOUT_MS;
    cfg->speed_kp              = M2006_SPEED_KP;
    cfg->speed_ki              = M2006_SPEED_KI;
    cfg->speed_kd              = M2006_SPEED_KD;

    switch (hardware->role)
    {
        case M2006_ROLE_ANGLE:
            cfg->gear_ratio             = M2006_ANGLE_GEAR_RATIO;
            cfg->default_mode           = M2006_ANGLE_DEFAULT_MODE;
            cfg->start_enabled          = (M2006_ANGLE_START_ENABLED != 0U);
            cfg->current_limit_a        = M2006_ANGLE_CURRENT_LIMIT_A;
            cfg->speed_limit_rad_s      = M2006_ANGLE_SPEED_LIMIT_RAD_S;
            cfg->positive_position_limit_rad_s = M2006_ANGLE_SPEED_LIMIT_RAD_S;
            cfg->mm_per_output_rev      = M2006_ANGLE_MM_PER_OUTPUT_REV;
            cfg->position_limit_enabled = (M2006_ANGLE_POSITION_LIMIT_ENABLE != 0U);
            cfg->position_min_rev       = M2006_ANGLE_POSITION_MIN_REV;
            cfg->position_max_rev       = M2006_ANGLE_POSITION_MAX_REV;
            cfg->position_deadband_rev  = M2006_ANGLE_POSITION_DEADBAND_REV;
            cfg->angle_deadband_rad     = M2006_ANGLE_DEADBAND_RAD;
            cfg->position_kp            = M2006_ANGLE_POSITION_KP;
            cfg->position_ki            = M2006_ANGLE_POSITION_KI;
            cfg->position_kd            = M2006_ANGLE_POSITION_KD;
            cfg->angle_kp               = M2006_ANGLE_KP;
            cfg->angle_ki               = M2006_ANGLE_KI;
            cfg->angle_kd               = M2006_ANGLE_KD;
            break;

        case M2006_ROLE_GRIPPER:
            cfg->default_mode           = M2006_GRIPPER_DEFAULT_MODE;
            cfg->start_enabled          = (M2006_GRIPPER_START_ENABLED != 0U);
            cfg->current_limit_a        = M2006_GRIPPER_CURRENT_LIMIT_A;
            cfg->speed_limit_rad_s      = M2006_GRIPPER_SPEED_LIMIT_RAD_S;
            cfg->positive_position_limit_rad_s = M2006_GRIPPER_CLOSE_MAX_RAD_S;
            cfg->mm_per_output_rev      = M2006_GRIPPER_MM_PER_OUTPUT_REV;
            cfg->position_limit_enabled = (M2006_GRIPPER_POSITION_LIMIT_ENABLE != 0U);
            cfg->position_min_rev       = M2006_GRIPPER_POSITION_MIN_REV;
            cfg->position_max_rev       = M2006_GRIPPER_POSITION_MAX_REV;
            cfg->position_deadband_rev  = M2006_GRIPPER_POSITION_DEADBAND_REV;
            cfg->angle_deadband_rad     = M2006_GRIPPER_ANGLE_DEADBAND_RAD;
            cfg->position_kp            = M2006_GRIPPER_POSITION_KP;
            cfg->position_ki            = M2006_GRIPPER_POSITION_KI;
            cfg->position_kd            = M2006_GRIPPER_POSITION_KD;
            cfg->angle_kp               = M2006_GRIPPER_ANGLE_KP;
            cfg->angle_ki               = M2006_GRIPPER_ANGLE_KI;
            cfg->angle_kd               = M2006_GRIPPER_ANGLE_KD;
            break;

        case M2006_ROLE_EXTENSION:
            cfg->esc_type               = 1U;
            cfg->gear_ratio             = M3508_GEAR_RATIO;
            cfg->torque_const_nm_per_a  = M3508_TORQUE_CONST_NM_PER_A;
            cfg->mm_per_output_rev      = M3508_MM_PER_OUTPUT_REV;
            cfg->default_mode           = M2006_MODE_SPEED;
            cfg->current_limit_a        = M3508_CURRENT_LIMIT_A;
            cfg->speed_limit_rad_s      = M3508_SPEED_LIMIT_RAD_S;
            cfg->positive_position_limit_rad_s = M3508_SPEED_LIMIT_RAD_S * M3508_PLACE_SPEED_SCALE;
            cfg->position_deadband_rev  = M3508_POSITION_DEADBAND_MM / M3508_MM_PER_OUTPUT_REV;
            cfg->position_kp            = M3508_POSITION_KP;
            cfg->speed_kp               = M3508_SPEED_KP;
            cfg->speed_ki               = M3508_SPEED_KI;
            cfg->speed_kd               = 0.0f;
            cfg->offline_timeout_ms     = M3508_OFFLINE_TIMEOUT_MS;
            break;

        default:
            return false;
    }
    return true;
}

static bool M2006_Nonnegative(float value)
{
    return M2006_IsFinite(value) && value >= 0.0f;
}

static bool M2006_GainsValid(float kp, float ki, float kd)
{
    return M2006_Nonnegative(kp) && M2006_Nonnegative(ki) && M2006_Nonnegative(kd);
}

/* 三种角色共用校验。ID 已登记、量程不匹配或参数非法都拒绝初始化。 */
static bool M2006_ConfigValid(const M2006_Config_t *cfg)
{
    if (cfg->esc_id < 1U || cfg->esc_id > M2006_MAX_MOTORS || M2006_FindMotor(cfg->esc_id) ||
        (cfg->direction != 1 && cfg->direction != -1) || cfg->esc_type > 1U ||
        cfg->default_mode > M2006_MODE_ANGLE || cfg->offline_timeout_ms == 0U)
    {
        return false;
    }

    const float max_a = (float)M2006_RawCurrentMax(cfg->esc_type) / M2006_RawPerAmp(cfg->esc_type);
    if (!M2006_IsFinite(cfg->gear_ratio) || cfg->gear_ratio <= 0.0f ||
        !M2006_Nonnegative(cfg->torque_const_nm_per_a) || !M2006_Nonnegative(cfg->mm_per_output_rev) ||
        !M2006_IsFinite(cfg->current_limit_a) || cfg->current_limit_a <= 0.0f || cfg->current_limit_a > max_a ||
        !M2006_IsFinite(cfg->speed_limit_rad_s) || cfg->speed_limit_rad_s <= 0.0f ||
        !M2006_IsFinite(cfg->positive_position_limit_rad_s) || cfg->positive_position_limit_rad_s < cfg->speed_limit_rad_s)
    {
        return false;
    }

    if (cfg->position_limit_enabled && (!M2006_IsFinite(cfg->position_min_rev) ||
        !M2006_IsFinite(cfg->position_max_rev) || cfg->position_min_rev >= cfg->position_max_rev))
    {
        return false;
    }
    return M2006_Nonnegative(cfg->position_deadband_rev) && M2006_Nonnegative(cfg->angle_deadband_rad) &&
           M2006_GainsValid(cfg->speed_kp, cfg->speed_ki, cfg->speed_kd) &&
           M2006_GainsValid(cfg->position_kp, cfg->position_ki, cfg->position_kd) &&
           M2006_GainsValid(cfg->angle_kp, cfg->angle_ki, cfg->angle_kd);
}

static void M2006_RuntimeInit(M2006_Motor_t *motor, const M2006_Config_t *cfg)
{
    memset(motor, 0, sizeof(*motor));

    motor->cfg = *cfg;
    motor->position_speed_scale = 1.0f;
    motor->present = true;
    motor->mode = cfg->default_mode;
    motor->enabled = cfg->start_enabled;
    motor->target = 0.0f;
    motor->unwrap_initialized = false;

    PID_Init(&motor->speed_pid,
             PID_SPEED,
             cfg->speed_kp, cfg->speed_ki, cfg->speed_kd,
             cfg->current_limit_a,
             cfg->current_limit_a);

    PID_Init(&motor->position_pid,
             PID_POSITION,
             cfg->position_kp, cfg->position_ki, cfg->position_kd,
             cfg->speed_limit_rad_s,
             cfg->speed_limit_rad_s);

    PID_Init(&motor->angle_pid,
             PID_POSITION,
             cfg->angle_kp, cfg->angle_ki, cfg->angle_kd,
             cfg->speed_limit_rad_s,
             cfg->speed_limit_rad_s);
}

/*============================== 对外接口 ==============================*/
M2006_Status_e M2006_Init(void)
{
    const uint8_t hardware_count = (uint8_t)(sizeof(s_m2006_hardware) /
                                             sizeof(s_m2006_hardware[0]));

    memset(&s_m2006_bus, 0, sizeof(s_m2006_bus));
    s_m2006_bus.can_bus = (BSP_CAN_Bus_e)M2006_CAN_BUS_INDEX;

    for (uint8_t index = 0U; index < hardware_count; index++)
    {
        M2006_Config_t cfg;
        if (!M2006_BuildConfig(&cfg, &s_m2006_hardware[index]) || !M2006_ConfigValid(&cfg))
        {
            return M2006_ERR_PARAM;
        }
        M2006_RuntimeInit(&s_m2006_bus.motors[cfg.esc_id - 1U], &cfg);
    }

    s_m2006_bus.motor_count = hardware_count;
    s_m2006_bus.initialized = true;

    if (BSP_CAN_RegisterRxCallback(s_m2006_bus.can_bus, M2006_RxCallback) != BSP_CAN_OK)
    {
        s_m2006_bus.initialized = false;
        return M2006_ERR_STATE;
    }

    return M2006_OK;
}

void M2006_Update(void)
{
    M2006_UpdateWithWheels(NULL);
}

void M2006_UpdateWithWheels(const int16_t wheels[4])
{
    if (!s_m2006_bus.initialized)
    {
        return;
    }

    M2006_PollQueue();
    M2006_UpdateOnline(HAL_GetTick());

    for (uint8_t index = 0U; index < M2006_MAX_MOTORS; index++)
    {
        M2006_Motor_t *motor = &s_m2006_bus.motors[index];

        if (motor->present)
        {
            M2006_ComputeControl(motor);
        }
    }

    /* 七台共线时闭环仍为 1 kHz，成对降频发送，给反馈留出带宽。 */
    if (wheels && s_m2006_bus.tx_div) { --s_m2006_bus.tx_div; return; }
    s_m2006_bus.tx_div = wheels ? CAN2_GROUP_TX_DIV - 1U : 0U;
    M2006_SendFrames(wheels);
}

uint8_t M2006_GetMotorCount(void)
{
    return s_m2006_bus.initialized ? s_m2006_bus.motor_count : 0U;
}

/* 按登记顺序返回第 index 台电机的 ESC ID，用于遍历失能/上报；越界返回 0。 */
uint8_t M2006_GetEscIdAt(uint8_t index)
{
    uint8_t seen = 0U;

    if ((!s_m2006_bus.initialized) || (index >= s_m2006_bus.motor_count))
    {
        return 0U;
    }

    for (uint8_t esc_id = 1U; esc_id <= M2006_MAX_MOTORS; esc_id++)
    {
        if (!s_m2006_bus.motors[esc_id - 1U].present)
        {
            continue;
        }

        if (seen == index)
        {
            return esc_id;
        }

        seen++;
    }

    return 0U;
}

uint32_t M2006_GetRxOverflow(void)
{
    return s_m2006_bus.rx_overflow;
}

static M2006_Status_e M2006_SetTargetInternal(M2006_Motor_t *motor, float target)
{
    float value = target;

    if ((motor == NULL) || (!M2006_IsFinite(target)))
    {
        return M2006_ERR_PARAM;
    }

    switch (motor->mode)
    {
        case M2006_MODE_CURRENT:
            value = M2006_Clamp(value, -motor->cfg.current_limit_a, motor->cfg.current_limit_a);
            break;

        case M2006_MODE_SPEED:
            value = M2006_Clamp(value, -motor->cfg.speed_limit_rad_s, motor->cfg.speed_limit_rad_s);
            break;

        case M2006_MODE_POSITION:
            if (motor->cfg.position_limit_enabled)
            {
                value = M2006_Clamp(value, motor->cfg.position_min_rev, motor->cfg.position_max_rev);
            }
            break;

        case M2006_MODE_ANGLE:
            value = M2006_WrapPi(value);
            break;

        default:
            return M2006_ERR_STATE;
    }

    motor->position_speed_scale = 1.0f;
    if (value == motor->target && motor->mode != M2006_MODE_ANGLE)
    {
        return M2006_OK;
    }

    if (motor->mode == M2006_MODE_ANGLE)
    {
        /* 把目标写成“当前连续测量值 + 折回后的最短误差”，跨 ±pi 不跳变。 */
        const float measurement = motor->position_rev * M2006_TWO_PI;

        motor->angle_target_cont_rad = measurement + M2006_WrapPi(value - measurement);
    }

    motor->target = value;
    return M2006_OK;
}

static M2006_Status_e M2006_SetModeAndTarget(uint8_t esc_id, M2006_Mode_e mode, float target)
{
    M2006_Motor_t *motor;

    if (!s_m2006_bus.initialized)
    {
        return M2006_ERR_STATE;
    }

    motor = M2006_FindMotor(esc_id);

    if (motor == NULL)
    {
        return M2006_ERR_NOT_FOUND;
    }

    M2006_SwitchMode(motor, mode);
    return M2006_SetTargetInternal(motor, target);
}

M2006_Status_e M2006_SetMode(uint8_t esc_id, M2006_Mode_e mode)
{
    M2006_Motor_t *motor;

    if (!s_m2006_bus.initialized)
    {
        return M2006_ERR_STATE;
    }

    if (mode > M2006_MODE_ANGLE)
    {
        return M2006_ERR_PARAM;
    }

    motor = M2006_FindMotor(esc_id);

    if (motor == NULL)
    {
        return M2006_ERR_NOT_FOUND;
    }

    M2006_SwitchMode(motor, mode);
    return M2006_OK;
}

M2006_Status_e M2006_SetTarget(uint8_t esc_id, float target)
{
    M2006_Motor_t *motor;

    if (!s_m2006_bus.initialized)
    {
        return M2006_ERR_STATE;
    }

    motor = M2006_FindMotor(esc_id);

    if (motor == NULL)
    {
        return M2006_ERR_NOT_FOUND;
    }

    return M2006_SetTargetInternal(motor, target);
}

M2006_Status_e M2006_SetCurrentA(uint8_t esc_id, float current_a)
{
    return M2006_SetModeAndTarget(esc_id, M2006_MODE_CURRENT, current_a);
}

M2006_Status_e M2006_SetSpeedRadS(uint8_t esc_id, float speed_rad_s)
{
    return M2006_SetModeAndTarget(esc_id, M2006_MODE_SPEED, speed_rad_s);
}

M2006_Status_e M2006_SetPositionRev(uint8_t esc_id, float position_rev)
{
    return M2006_SetModeAndTarget(esc_id, M2006_MODE_POSITION, position_rev);
}

M2006_Status_e M2006_SetPositionRevScaled(uint8_t esc_id, float position_rev, float scale)
{
    if (!M2006_IsFinite(scale) || scale <= 0.0f) { return M2006_ERR_PARAM; }
    M2006_Status_e rc = M2006_SetPositionRev(esc_id, position_rev);
    if (rc != M2006_OK) { return rc; }
    M2006_Motor_t *motor = M2006_FindMotor(esc_id);
    if (scale != 1.0f && motor->target < motor->position_rev)
    {
        /* 反向定位先清除原来的夹紧预载，保留新目标。 */
        M2006_ResetControl(motor, false);
        scale = -scale;
    }
    motor->position_speed_scale = scale;
    return M2006_OK;
}

M2006_Status_e M2006_HoldPosition(uint8_t esc_id, float preload_a)
{
    M2006_Motor_t *motor = M2006_FindMotor(esc_id);
    if (motor == NULL) { return M2006_ERR_NOT_FOUND; }
    if (!s_m2006_bus.initialized || !motor->enabled || motor->mode != M2006_MODE_POSITION)
    {
        return M2006_ERR_STATE;
    }
    if (!motor->online || !motor->has_feedback) { return M2006_ERR_NO_FEEDBACK; }
    if (!M2006_IsFinite(preload_a)) { return M2006_ERR_PARAM; }
    if (motor->cfg.position_limit_enabled &&
        (motor->position_rev <= motor->cfg.position_min_rev || motor->position_rev >= motor->cfg.position_max_rev))
    {
        return M2006_ERR_STATE;
    }

    M2006_ResetControl(motor, true);
    const float limit = motor->speed_pid.max_iout;
    motor->speed_pid.iout = M2006_Clamp(preload_a, -limit, limit);
    return M2006_OK;
}

M2006_Status_e M2006_SetLinearMm(uint8_t esc_id, float position_mm)
{
    M2006_Motor_t *motor;

    if (!s_m2006_bus.initialized)
    {
        return M2006_ERR_STATE;
    }

    motor = M2006_FindMotor(esc_id);

    if (motor == NULL)
    {
        return M2006_ERR_NOT_FOUND;
    }

    if (motor->cfg.mm_per_output_rev <= 0.0f)
    {
        return M2006_ERR_UNSUPPORTED;
    }

    M2006_SwitchMode(motor, M2006_MODE_POSITION);
    return M2006_SetTargetInternal(motor, position_mm / motor->cfg.mm_per_output_rev);
}

M2006_Status_e M2006_SetAngleRad(uint8_t esc_id, float angle_rad)
{
    return M2006_SetModeAndTarget(esc_id, M2006_MODE_ANGLE, angle_rad);
}

M2006_Status_e M2006_AddAngleRad(uint8_t esc_id, float delta_rad)
{
    M2006_Motor_t *motor = M2006_FindMotor(esc_id);
    if (!s_m2006_bus.initialized) { return M2006_ERR_STATE; }
    if (motor == NULL) { return M2006_ERR_NOT_FOUND; }
    if (!motor->online || !motor->has_feedback) { return M2006_ERR_NO_FEEDBACK; }
    if (!motor->enabled || motor->mode != M2006_MODE_ANGLE) { return M2006_ERR_STATE; }

    const float target = motor->angle_target_cont_rad + delta_rad;
    if (!M2006_IsFinite(target)) { return M2006_ERR_PARAM; }

    /* 仅折回对外显示的单圈角，闭环目标保留符号，避免连按 180° 时走反向。 */
    motor->angle_target_cont_rad = target;
    motor->target = M2006_WrapPi(target);
    return M2006_OK;
}

M2006_Status_e M2006_AddAngleCounts(uint8_t esc_id, int32_t counts)
{
    const M2006_Motor_t *motor = M2006_FindMotor(esc_id);
    if (motor == NULL) { return M2006_ERR_NOT_FOUND; }
    /* 指令与反馈使用同一单位，标定的计数差不受减速比设置影响。 */
    return M2006_AddAngleRad(esc_id, M2006_CountsToRev(motor, counts) * M2006_TWO_PI);
}

M2006_Status_e M2006_SetEnabled(uint8_t esc_id, bool enabled)
{
    M2006_Motor_t *motor;

    if (!s_m2006_bus.initialized)
    {
        return M2006_ERR_STATE;
    }

    motor = M2006_FindMotor(esc_id);

    if (motor == NULL)
    {
        return M2006_ERR_NOT_FOUND;
    }

    if (motor->enabled != enabled)
    {
        motor->enabled = enabled;
        /* 已有反馈时目标跟随当前值，避免使能瞬间跳变。 */
        M2006_ResetControl(motor, motor->has_feedback);
        /* 0 电流由下一个 1 kHz 周期统一发出，保证 CAN 发送只在 MotorTask 里发生。 */
    }

    return M2006_OK;
}

M2006_Status_e M2006_SetZero(uint8_t esc_id)
{
    M2006_Motor_t *motor;

    if (!s_m2006_bus.initialized)
    {
        return M2006_ERR_STATE;
    }

    motor = M2006_FindMotor(esc_id);

    if (motor == NULL)
    {
        return M2006_ERR_NOT_FOUND;
    }

    if (!motor->unwrap_initialized)
    {
        return M2006_ERR_NO_FEEDBACK;
    }

    motor->zero_counts = motor->total_counts;
    M2006_UpdateDerived(motor);
    M2006_ResetControl(motor, true);

    return M2006_OK;
}

M2006_Status_e M2006_GetState(uint8_t esc_id, M2006_State_t *state)
{
    const M2006_Motor_t *motor;

    if ((!s_m2006_bus.initialized) || (state == NULL))
    {
        return M2006_ERR_PARAM;
    }

    motor = M2006_FindMotor(esc_id);

    if (motor == NULL)
    {
        return M2006_ERR_NOT_FOUND;
    }

    memset(state, 0, sizeof(*state));

    state->online              = motor->online;
    state->enabled             = motor->enabled;
    state->has_feedback        = motor->has_feedback;
    state->raw_angle           = motor->raw_angle;
    state->mode                = motor->mode;
    state->target              = motor->target;
    state->position_rev        = motor->position_rev;
    state->mm_valid            = (motor->cfg.mm_per_output_rev > 0.0f);
    state->position_mm         = state->mm_valid
                                     ? (motor->position_rev * motor->cfg.mm_per_output_rev)
                                     : 0.0f;
    state->angle_rad           = motor->angle_rad;
    if (motor->mode == M2006_MODE_ANGLE)
    {
        state->angle_error_rad = motor->angle_target_cont_rad - motor->position_rev * M2006_TWO_PI;
    }
    state->speed_rad_s         = motor->speed_rad_s;
    state->current_a           = motor->current_a;
    state->torque_nm           = motor->current_a * motor->cfg.torque_const_nm_per_a;
    state->temperature_c       = motor->temperature_c;
    state->temperature_valid   = motor->temperature_valid;
    state->current_command_a   = motor->current_command_a;
    state->current_command_raw = motor->current_command_raw;
    state->speed_setpoint      = motor->speed_setpoint;
    state->rx_count            = motor->rx_count;
    state->error_count         = motor->error_count;
    state->last_rx_ms          = motor->last_rx_ms;

    return M2006_OK;
}
