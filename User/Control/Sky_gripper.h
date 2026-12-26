#ifndef _SKY_GRIPPER_H
#define _SKY_GRIPPER_H

#include <stdbool.h>
#include <stdint.h>

#include "m2006.h"
#include "dm4310_v12.h"

/* ID1 角度接口 + ID2 夹爪状态机。所有命令和 Update 在 MotorTask
 * 1 kHz 上下文串行调用。通道 5/8 翻转，通道 6/7 选动作，通道 9 启动。 */

#define SKY_ANGLE_ESC_ID        1U
#define SKY_GRIPPER_ESC_ID      2U

typedef enum
{
    SKY_GRIPPER_DISABLED = 0,       //失能
    SKY_GRIPPER_IDLE,               //已使能，无运动
    SKY_GRIPPER_HOMING,             //向张开限位回零
    SKY_GRIPPER_OPENING,            //正在张开
    SKY_GRIPPER_OPEN,               //已张开
    SKY_GRIPPER_CLOSING,            //正在夹紧
    SKY_GRIPPER_GRIPPING,           //到位或接触方块，保持位置目标
    SKY_GRIPPER_FAULT               //回零超时/方向反/电机掉线
} Sky_Gripper_State_e;

typedef struct
{
    Sky_Gripper_State_e state;      //当前状态
    bool homed;                     //是否已回零/设零
    bool online;                    //ID2 反馈是否在线
    bool enabled;                   //ID2 是否使能
    bool contact;                   // 仅在 GRIPPING 且夹持判据成立时为真
    float window_current_a;          // 最近完整窗口的平均闭合电流
    bool at_target;                 //是否到目标死区
    bool hold_time_warn;            //长时保持提示，不自动松开
    float target_gap_mm;            //目标名义间距，mm
    float speed_mm_s;               //收缩方向线速度，mm/s
    uint32_t hold_time_ms;           //保持时间，ms
    float gap_mm;                   //名义间距，mm
    float closure_mm;               //当前收缩量，mm
    float target_closure_mm;        //目标收缩量，mm
    float current_a;                //反馈电流，A
} Sky_Gripper_Status_t;

/* 在 M2006_Init() 后、启动 CAN 前调用，统一注册并初始化夹爪各轴。 */
void Sky_Gripper_Init(void);

/* 1 kHz：升降初始化流程 + 夹爪/旋转更新，在 MotorTask 的 M2006_Update() 后调用。 */
void Sky_Gripper_Update(void);

/*============================== ID1 角度关节 ==============================*/
int Sky_Angle_SetAngleRad(float angle_rad);
/* 相对转动要求反馈在线，按连续目标累加，正向为逆时针。 */
int Sky_Angle_RotateDeltaRad(float delta_rad);
int Sky_Angle_RotatePositive90(void);
int Sky_Angle_RotateNegative90(void);
int Sky_Angle_Rotate180(void);
int Sky_Angle_SetZero(void);

/*============================== DM4310 夹爪轴旋转 ==============================*/
void Sky_Wrist_Update(void);
float Sky_Wrist_CommandRad(void);  // 当前斜坡指令，输出轴坐标
/* 输入夹爪轴目标角，rad；无新目标时持续保持最后目标。 */
int Sky_Wrist_SetAngleRad(float gripper_axis_angle_rad);
/* 直接使用 0x51 输出轴绝对角，单位 rad，超出软限位时拒绝。 */
int Sky_Wrist_SetMotorAngleRad(float angle_rad);
int Sky_Wrist_Disable(void);

/*============================== ID2 夹爪 ==============================*/
/* 回零需在线反馈；回零后张开到离硬限位 1 mm。 */
int Sky_Gripper_Home(void);
/* 仅在机构位于完全张开硬限位时调用；标定当前位置为零点。 */
int Sky_Gripper_SetZero(void);
/* 以下定位接口必须已回零；输入会限幅，非有限数返回参数错误。 */
int Sky_Gripper_SetGapMm(float gap_mm);
int Sky_Gripper_SetClosureMm(float closure_mm);
int Sky_Gripper_MoveClosureMm(float delta_mm);
/* 保持当前位置也要求已回零，避免未标定的位置软限位引起跳动。 */
int Sky_Gripper_Hold(void);
bool Sky_Gripper_IsHomed(void);
int Sky_Gripper_Open(void);
int Sky_Gripper_Close(void);
int Sky_Gripper_Stop(void);
int Sky_Gripper_GetStatus(Sky_Gripper_Status_t *out);

/*============================== 遥控诊断 ==============================*/
extern volatile uint32_t sky_rc_presses, sky_rc_starts;  // C 按下次数、动作启动成功次数
uint32_t Sky_Rc_FrameCount(void);
bool Sky_Rc_IsOnline(void);

#endif
