#ifndef PID_H
#define PID_H

#include <stdint.h>


enum PID_MODE
{
    PID_POSITION = 1U,
    PID_SPEED,
    PID_DELTA
};

/*---------------------------------------------------------------PID统一结构体---------------------------------------------------------------*/
typedef struct
{
    uint8_t mode;                   //PID计算模式

    float kp;                       //比例系数
    float ki;                       //积分系数
    float kd;                       //微分系数

    float set;                      //目标值
    float get;                      //反馈值
    float out;                      //PID总输出

    float pout;                     //比例项输出
    float iout;                     //积分项输出
    float dout;                     //微分项输出

    float max_out;                  //总输出限幅
    float max_iout;                 //积分输出限幅

    float err[3];                   //当前、上次、上上次误差
    float dbuf[3];                  //微分项缓存
} PID_t;

/*--------------------------------------------------------------M2006电机PID组--------------------------------------------------------------*/
typedef struct
{
    PID_t ID1;
    PID_t ID2;
    PID_t ID3;
    PID_t ID4;
    PID_t ID5;
    PID_t ID6;
    PID_t ID7;
    PID_t ID8;
} M2006_PID_t;

/*--------------------------------------------------------------M3508电机PID组--------------------------------------------------------------*/
typedef struct
{
    PID_t ID1;
    PID_t ID2;
    PID_t ID3;
    PID_t ID4;
    PID_t ID5;
    PID_t ID6;
    PID_t ID7;
    PID_t ID8;
} M3508_PID_t;

/*--------------------------------------------------------------GM6020电机PID组--------------------------------------------------------------*/
typedef struct
{
    PID_t ID1;
    PID_t ID2;
    PID_t ID3;
    PID_t ID4;
    PID_t ID5;
    PID_t ID6;
    PID_t ID7;
} M6020_PID_t;

extern M2006_PID_t motor_2006_speed;
extern M2006_PID_t motor_2006_angle;
extern M3508_PID_t motor_3508_speed;
extern M3508_PID_t motor_3508_angle;
extern M6020_PID_t motor_6020_speed;
extern M6020_PID_t motor_6020_angle;

void PID_Init(PID_t *pid, uint8_t mode, float kp, float ki, float kd, float max_out, float max_iout);
float PID_Calc(PID_t *pid, float set, float get);
void PID_Clear(PID_t *pid);
void PID_User_Init(void);

#endif
