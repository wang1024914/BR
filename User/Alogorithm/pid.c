#include "pid.h"
#include "Motor_config.h"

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

/*----------------------------------------------------------------PID计算----------------------------------------------------------------*/
float PID_Calc(PID_t *pid, float set, float get)
{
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
        pid->iout += pid->ki * pid->err[0];

        pid->dbuf[2] = pid->dbuf[1];
        pid->dbuf[1] = pid->dbuf[0];
        pid->dbuf[0] = pid->err[0] - pid->err[1];
        pid->dout    = pid->kd * pid->dbuf[0];

        PID_Limit(&pid->iout, pid->max_iout);
        pid->out = pid->pout + pid->iout + pid->dout;
    }

    PID_Limit(&pid->out, pid->max_out);

    return pid->out;
}

void PID_User_Init(void)
{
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
    PID_Init(&motor_3508_speed.ID4,
             PID_SPEED,
             10.0f, 0.0f, 0.5f,
             M3508_OUTPUT_MAX,
             3000.0f);

    PID_Init(&motor_3508_angle.ID4,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID5 ----------------*/
    PID_Init(&motor_3508_speed.ID5,
             PID_SPEED,
             10.0f, 0.0f, 0.5f,
             M3508_OUTPUT_MAX,
             3000.0f);

    PID_Init(&motor_3508_angle.ID5,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID6 ----------------*/
    PID_Init(&motor_3508_speed.ID6,
             PID_SPEED,
             10.0f, 0.0f, 0.5f,
             M3508_OUTPUT_MAX,
             3000.0f);

    PID_Init(&motor_3508_angle.ID6,
             PID_POSITION,
             0.2f, 0.0f, 0.0f,
             3000.0f,
             0.0f);

    /*---------------- M3508 ID7 ----------------*/
    PID_Init(&motor_3508_speed.ID7,
             PID_SPEED,
             10.0f, 0.0f, 0.5f,
             M3508_OUTPUT_MAX,
             3000.0f);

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
