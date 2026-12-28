#ifndef _M2006_H
#define _M2006_H

#include <stdbool.h>
#include <stdint.h>

/*---------------------------------------------------------------Motor2006 约束---------------------------------------------------------------*/
#define M2006_MAX_MOTORS                8U                      // 一条 CAN 总线最多挂 8 台 M2006，ID 1~8

/*---------------------------------------------------------------返回状态---------------------------------------------------------------*/
typedef enum
{
    M2006_OK = 0U,                  //操作成功
    M2006_ERR_PARAM,                //参数非法
    M2006_ERR_NOT_FOUND,            //电机 ID 未配置
    M2006_ERR_STATE,                //驱动未初始化或 CAN 注册失败
    M2006_ERR_NO_FEEDBACK,          //尚未收到反馈，无法回零
    M2006_ERR_UNSUPPORTED           //未配置 mm_per_output_rev，不能用 mm 接口
} M2006_Status_e;

/*---------------------------------------------------------------控制模式---------------------------------------------------------------*/
typedef enum
{
    M2006_MODE_CURRENT = 0U,        //电流模式：目标单位 A（输出轴转矩电流）
    M2006_MODE_SPEED,               //速度模式：目标单位 rad/s（输出轴）
    M2006_MODE_POSITION,            //位置模式：目标单位 rev（输出轴多圈）
    M2006_MODE_ANGLE                //角度模式：目标单位 rad（输出轴单圈，走最短路径）
} M2006_Mode_e;

/*---------------------------------------------------------------电机角色---------------------------------------------------------------*/
typedef enum
{
    M2006_ROLE_ANGLE = 0U,          //角度关节：ANGLE 模式，单圈最短路径
    M2006_ROLE_GRIPPER,             //夹爪：POSITION 模式，多圈位置
    M2006_ROLE_EXTENSION            //前后伸缩：M3508 + C620，正向前伸
} M2006_Role_e;

/*---------------------------------------------------------------电机表条目---------------------------------------------------------------*/
typedef struct
{
    uint8_t esc_id;                 //电调 ID，1~8，同一条总线上不能重复
    int8_t direction;               //安装方向，+1/-1，同时作用于反馈和指令
    M2006_Role_e role;              //角色，决定套用 Motor_config.h 里哪一组参数
} M2006_Hardware_t;

/*---------------------------------------------------------------状态快照---------------------------------------------------------------*/
typedef struct
{
    bool online;                    //已收到反馈且未超时，online 为真时 has_feedback 必为真
    bool enabled;                   //软件使能
    bool has_feedback;              //是否收到过反馈
    uint16_t raw_angle;             //转子单圈编码器计数，0..8191
    M2006_Mode_e mode;              //当前控制模式
    float target;                   //当前目标，单位随 mode 变化

    float position_rev;             //输出轴多圈位置，单位 rev（已减零点）
    float position_mm;              //输出轴直线位置，单位 mm；mm_valid 为 true 时有效
    bool mm_valid;                  //是否配置了 mm_per_output_rev
    float angle_rad;                //输出轴单圈角度，单位 rad，范围 [-pi, pi]
    float angle_error_rad;          // ANGLE 模式连续目标减实测值，rad，保留转向和整圈差值
    float speed_rad_s;              //输出轴角速度，单位 rad/s
    float current_a;                //输出轴转矩电流反馈，单位 A
    float torque_nm;                //输出轴转矩估算，单位 N·m
    float temperature_c;            //电调温度，单位 °C
    bool temperature_valid;         //温度字段是否有效

    float current_command_a;        //本周期下发的电流，单位 A（已限幅，未乘方向）
    int16_t current_command_raw;    //本周期下发的原始电流值，已乘方向
    float speed_setpoint;           //位置/角度环输出的速度设定，单位 rad/s

    uint32_t rx_count;              //累计有效反馈帧数
    uint32_t error_count;           //累计离线/解析错误次数
    uint32_t last_rx_ms;            //最近一次反馈时间戳，单位 ms
} M2006_State_t;

/*---------------------------------------------------------------M2006 接口---------------------------------------------------------------*/
/*
 * 使用约定：
 *   - M2006_Init() 在调度器启动前调用，注册 CAN 接收回调；
 *   - MotorTask 每 1 ms 调用 M2006_UpdateWithWheels，按 CAN2_GROUP_TX_DIV 分频发送；
 *   - 其余 M2006_Set* / M2006_GetState() 建议在 MotorTask 或控制任务里调用，
 *     不要在中断里调用；跨任务并发写同一台电机时由调用者保证串行。
 */
M2006_Status_e M2006_Init(void);
void M2006_Update(void);
/* 接入行走时替代 M2006_Update，每周期按 ID4~7 传入 C620 原始电流（±16384）。
 * 停车传四个零，NULL 表示未接入行走，不发送空的 0x1FF 帧。 */
void M2006_UpdateWithWheels(const int16_t wheels[4]);

uint8_t M2006_GetMotorCount(void);
uint8_t M2006_GetEscIdAt(uint8_t index);
uint32_t M2006_GetRxOverflow(void);

M2006_Status_e M2006_SetMode(uint8_t esc_id, M2006_Mode_e mode);
M2006_Status_e M2006_SetTarget(uint8_t esc_id, float target);

M2006_Status_e M2006_SetCurrentA(uint8_t esc_id, float current_a);
M2006_Status_e M2006_SetSpeedRadS(uint8_t esc_id, float speed_rad_s);
M2006_Status_e M2006_SetPositionRev(uint8_t esc_id, float position_rev);
/* scale > 0，按本次定位的运动方向缩放速度，仍受对应方向的原限速约束。 */
M2006_Status_e M2006_SetPositionRevScaled(uint8_t esc_id, float position_rev, float scale);
/* 位置模式下锁定实测位置，按负载电流预置速度环积分，后续保持闭环。 */
M2006_Status_e M2006_HoldPosition(uint8_t esc_id, float preload_a);
M2006_Status_e M2006_SetLinearMm(uint8_t esc_id, float position_mm);
M2006_Status_e M2006_SetAngleRad(uint8_t esc_id, float angle_rad);

/* 在连续角度目标上累加，保留大于等于半圈时指定的方向。 */
M2006_Status_e M2006_AddAngleRad(uint8_t esc_id, float delta_rad);
/* 按带方向的编码器计数增量追加目标，沿用连续角度闭环。 */
M2006_Status_e M2006_AddAngleCounts(uint8_t esc_id, int32_t counts);
M2006_Status_e M2006_SetEnabled(uint8_t esc_id, bool enabled);
M2006_Status_e M2006_SetZero(uint8_t esc_id);
M2006_Status_e M2006_GetState(uint8_t esc_id, M2006_State_t *state);

#endif
