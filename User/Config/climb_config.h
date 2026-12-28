#pragma once

#include "Chassis_lift_config.h"   // 引用 LIFT_TRAVEL_MM，爬台阶时升到最高行程

/*============================== 爬升高度 ==============================*/
#define CLIMB_SUPPORT_MM           LIFT_TRAVEL_MM   // 爬台阶时四组 RS02 伸出量/底盘升高量，mm；升到最高（= LIFT_TRAVEL_MM 314），轮组收回零位时轮底高出 L2 顶面 14
#define CLIMB_CLEAR_MM             0.0f     // 前支撑越 L2 边的抬高余量，mm；支撑高度已取最大行程，余量置 0
#define CLIMB_WHEEL_MM             0.0f     // 抬轮阶段该组轮组收回到机械零位（高度 0），mm；此时轮底比 L2 顶面低 17（支架离地间隙）

/*============================== 爬升行驶 ==============================*/
#define CLIMB_DRIVE_SPEED_MM_S     200.0f   // 流程自动前进/后退的速度，mm/s；改动前确认轮胎不打滑
#define CLIMB_FRONT_ON_MM          150.0f  // 上 L2“前支撑杆上 L2”阶段距离，mm；底盘升起后麦轮前进约 15cm 让前支撑杆越过 L2 边，现场标定
#define CLIMB_FORWARD_MM           640.0f   // 上 L2“前移”阶段距离，mm；前轮上 L2 后再前进 30cm（原 340 = 走到后轮前缘顶立面，+300），现场标定
#define CLIMB_REAR_SUPPORT_MM      180.0f   // 上 L2“后支撑”阶段距离，mm；后轮顶墙、抬后轮后前进到后支撑杆过 L2 边（模型支架 x=±280 算 173.5，留余量）
#define CLIMB_ADVANCE_REAR_MM      150.0f   // 上 L2“后移”阶段距离，mm；后支撑完成后继续前进落稳，现场标定
#define CLIMB_DOWN_EDGE_MM         150.0f   // 下 L2“倒车出边”阶段距离，mm；到后轮离开 L2 边缘，现场标定
#define CLIMB_DOWN_REAR_DRIVE_MM   200.0f   // 下 L2“后轮落地倒车”阶段距离，mm；现场标定
#define CLIMB_DOWN_FRONT_DRIVE_MM  150.0f   // 下 L2“前轮出边倒车”阶段距离，mm；现场标定

/*============================== 爬升触发 ==============================*/
#define CLIMB_MODE_STAIR           1        // E 开关（ch[5]）按下时为 1，上下楼梯模式；松开为 0（其他模式）
#define CLIMB_ACTION_UP            1        // F 开关（ch[6]）档位：1（-100 档）= 上楼梯
#define CLIMB_ACTION_DOWN          2        // F 开关（ch[6]）档位：2（0 档）= 下楼梯；3（100 档）预留五色石
