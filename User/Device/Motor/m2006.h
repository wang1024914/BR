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

/*---------------------------------------------------------------状态快照---------------------------------------------------------------*/
typedef struct
{
    bool online;                    //反馈是否在超时时间内
    bool enabled;                   //软件使能
    bool has_feedback;              //是否收到过反馈
    M2006_Mode_e mode;              //当前控制模式
    float target;                   //当前目标，单位随 mode 变化

    float position_rev;             //输出轴多圈位置，单位 rev（已减零点）
    float position_mm;              //输出轴直线位置，单位 mm；mm_valid 为 true 时有效
    bool mm_valid;                  //是否配置了 mm_per_output_rev
    float angle_rad;                //输出轴单圈角度，单位 rad，范围 [-pi, pi]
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
 *   - M2006_Update() 由 MotorTask 固定 1 kHz 调用，负责解析、闭环和发帧；
 *   - 其余 M2006_Set* / M2006_GetState() 建议在 MotorTask 或控制任务里调用，
 *     不要在中断里调用；跨任务并发写同一台电机时由调用者保证串行。
 */
M2006_Status_e M2006_Init(void);
void M2006_Update(void);

uint8_t M2006_GetMotorCount(void);
uint32_t M2006_GetRxOverflow(void);

M2006_Status_e M2006_SetMode(uint8_t esc_id, M2006_Mode_e mode);
M2006_Status_e M2006_SetTarget(uint8_t esc_id, float target);

M2006_Status_e M2006_SetCurrentA(uint8_t esc_id, float current_a);
M2006_Status_e M2006_SetSpeedRadS(uint8_t esc_id, float speed_rad_s);
M2006_Status_e M2006_SetPositionRev(uint8_t esc_id, float position_rev);
M2006_Status_e M2006_SetLinearMm(uint8_t esc_id, float position_mm);
M2006_Status_e M2006_SetAngleRad(uint8_t esc_id, float angle_rad);

M2006_Status_e M2006_SetEnabled(uint8_t esc_id, bool enabled);
M2006_Status_e M2006_SetZero(uint8_t esc_id);
M2006_Status_e M2006_GetState(uint8_t esc_id, M2006_State_t *state);

#endif
