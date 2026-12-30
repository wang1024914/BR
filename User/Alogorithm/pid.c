// 电机闭环计算与各通道初始化。
#include "pid.h"
#include "Motor_config.h"
#include <math.h>

M3508_PID_t motor_3508_speed;                               //M3508速度环PID
M3508_PID_t motor_3508_angle;                               //M3508位置环PID
M6020_PID_t motor_6020_speed;                               //GM6020速度环PID
M6020_PID_t motor_6020_angle;                               //GM6020位置环PID

/*---------------------------------------------------------------PID输出限幅---------------------------------------------------------------*/
static void PID_Limit(float *value, float max_value)
{
    if (*value > max_value)
    {
        *value = max_value;
    }
    else if (*value < -max_value)
    {
        *value = -max_value;
    }
}

/*----------------------------------------------------------------清空PID数据----------------------------------------------------------------*/
void PID_Clear(PID_t *pid)
{
    pid->set  = 0.0f;
    pid->get  = 0.0f;
    pid->out  = 0.0f;
    pid->feed = 0.0f;
    pid->pout = 0.0f;
    pid->iout = 0.0f;
    pid->dout = 0.0f;

    for (uint8_t index = 0U; index < 3U; index++)
    {
        pid->err[index]  = 0.0f;
        pid->dbuf[index] = 0.0f;
    }
}

/*----------------------------------------------------------------初始化PID----------------------------------------------------------------*/
void PID_Init(PID_t *pid, uint8_t mode, float kp, float ki, float kd, float max_out, float max_iout)
{
    pid->mode     = mode;
    pid->kp       = kp;
    pid->ki       = ki;
    pid->kd       = kd;
    pid->max_out  = max_out;
    pid->max_iout = max_iout;

    PID_Clear(pid);
}

// 底盘停车仍保留比例制动，清掉上一次运动的积分。
static void PID_ChassisIntegral(PID_t *pid, float last)
{
    float delta = pid->ki * pid->err[0];
    float next = pid->iout + delta;
    float out;

    if (fabsf(pid->set) <= CHASSIS_SPEED_I_RESET_RPM || last * pid->set < 0.0f)
    {
        pid->iout = 0.0f;
        return;
    }

    // 误差过大时只允许退积分，最多退到零。
    if (fabsf(pid->err[0]) > CHASSIS_SPEED_I_BAND_RPM)
    {
        if (delta * pid->iout < 0.0f)
        {
            pid->iout = fabsf(delta) >= fabsf(pid->iout) ? 0.0f : next;
        }
        return;
    }

    // 饱和时禁止同向累积，保留反向消除饱和的能力。
    PID_Limit(&next, pid->max_iout);
    out = pid->pout + next + pid->dout + pid->feed;
    if ((out > pid->max_out && delta > 0.0f) || (out < -pid->max_out && delta < 0.0f))
    {
        return;
    }

    pid->iout = next;
}

/*----------------------------------------------------------------PID计算----------------------------------------------------------------*/
float PID_Calc(PID_t *pid, float set, float get)
{
    const float previous_set = pid->set;
    pid->set = set;
    pid->get = get;

    pid->err[2] = pid->err[1];
    pid->err[1] = pid->err[0];
    pid->err[0] = set - get;

    if (pid->mode == PID_DELTA)
    {
        pid->pout = pid->kp * (pid->err[0] - pid->err[1]);
        pid->iout = pid->ki * pid->err[0];
        pid->dout = pid->kd * (pid->err[0] - 2.0f * pid->err[1] + pid->err[2]);

        PID_Limit(&pid->iout, pid->max_iout);
        pid->out += pid->pout + pid->iout + pid->dout;
    }
    else
    {
        pid->pout = pid->kp * pid->err[0];
        pid->dbuf[2] = pid->dbuf[1];
        pid->dbuf[1] = pid->dbuf[0];
        pid->dbuf[0] = pid->err[0] - pid->err[1];
        pid->dout    = pid->kd * pid->dbuf[0];

        if (pid->mode == PID_CHASSIS_SPEED)
        {
            PID_ChassisIntegral(pid, previous_set);
        }
        else
        {
            pid->iout += pid->ki * pid->err[0];
            PID_Limit(&pid->iout, pid->max_iout);
        }
        pid->out = pid->pout + pid->iout + pid->dout;
        if (pid->mode == PID_CHASSIS_SPEED)
        {
            pid->out += pid->feed;
        }
    }

    PID_Limit(&pid->out, pid->max_out);

    return pid->out;
}

void PID_User_Init(void)
{
    const float kv[] = CHASSIS_FEED_KV;
    const float ka[] = CHASSIS_FEED_KA;
    PID_t *wheels[] = {&motor_3508_speed.ID4, &motor_3508_speed.ID6,
                       &motor_3508_speed.ID7, &motor_3508_speed.ID5};

    // 按底盘轮序统一速度环，其余电机仍沿用原有参数。
    for (unsigned i = 0; i < sizeof(wheels) / sizeof(wheels[0]); ++i)
    {
        PID_Init(wheels[i], PID_CHASSIS_SPEED, CHASSIS_SPEED_KP, CHASSIS_SPEED_KI,
                 CHASSIS_SPEED_KD, M3508_OUTPUT_MAX, CHASSIS_SPEED_I_MAX);
        wheels[i]->kv = kv[i];
        wheels[i]->ka = ka[i];
    }

    /*---------------- M3508 ID1 ----------------*/
    PID_Init(&motor_3508_speed.ID1,
             PID_SPEED,
             10.0f, 0.0f, 0.5f,
             M3508_OUTPUT_MAX,
             0.0f);

    PID_Init(&motor_3508_angle.ID1,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID2 ----------------*/
    PID_Init(&motor_3508_speed.ID2,
             PID_SPEED,
             10.0f, 0.0f, 0.5f,
             M3508_OUTPUT_MAX,
             3000.0f);

    PID_Init(&motor_3508_angle.ID2,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID3 ----------------*/
    PID_Init(&motor_3508_speed.ID3,
             PID_SPEED,
             10.0f, 0.0f, 0.5f,
             M3508_OUTPUT_MAX,
             3000.0f);

    PID_Init(&motor_3508_angle.ID3,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID4 ----------------*/
    PID_Init(&motor_3508_angle.ID4,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID5 ----------------*/
    PID_Init(&motor_3508_angle.ID5,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID6 ----------------*/
    PID_Init(&motor_3508_angle.ID6,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID7 ----------------*/
    PID_Init(&motor_3508_angle.ID7,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID8 ----------------*/
    PID_Init(&motor_3508_speed.ID8,
             PID_SPEED,
             10.0f, 0.0f, 0.5f,
             M3508_OUTPUT_MAX,
             3000.0f);

    PID_Init(&motor_3508_angle.ID8,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);
}
