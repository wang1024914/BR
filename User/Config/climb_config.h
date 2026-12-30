#pragma once

#include "Chassis_lift_config.h"   // 引用 LIFT_TRAVEL_MM，爬台阶时升到最高行程

/*============================== 爬升高度 ==============================*/
#define CLIMB_SUPPORT_MM           LIFT_TRAVEL_MM   // 爬台阶时四组 RS02 伸出量/底盘升高量，mm；0..LIFT_TRAVEL_MM，减小会降低越障高度，实际余量需带载测量
#define CLIMB_CLEAR_MM             0.0f     // 前支撑越 L2 边的抬高余量，mm；支撑高度已取最大行程，余量置 0
#define CLIMB_WHEEL_MM             0.0f     // 抬轮阶段该组轮组收回到机械零位（高度 0），mm；0..LIFT_TRAVEL_MM，增大会减少抬轮高度

/*============================== 爬升行驶 ==============================*/
#define CLIMB_DRIVE_HOLD           1U      // 行驶段控制方式，1=按住 E 走、松开停（人看着停，不再按里程自动停）；0=按里程自动停
#define CLIMB_DRIVE_SPEED_MM_S     200.0f  // 预升直行上限、越边和下楼速度，毫米每秒，正值，减小更便于对位
#define CLIMB_UP_CRUISE_MM_S       250.0f  // 上楼按住前进的中段速度，毫米每秒，不低于越边速度，增大缩短前移时间
#define CLIMB_SPIN_MM_S             200.0f  // 仅上楼抬后轮时的抓边速度，毫米每秒，正值，调高更易打滑
#define CLIMB_FRONT_ON_MM          150.0f  // 上 L2“前支撑杆上 L2”阶段距离，mm；底盘升起后麦轮前进约 15cm 让前支撑杆越过 L2 边，现场标定
#define CLIMB_FORWARD_MM           360.0f   // 上 L2“前移”阶段距离，mm；前轮上 L2 前进 36cm
#define CLIMB_REAR_SUPPORT_MM      180.0f   // 上 L2“后支撑”阶段距离，mm；后轮顶墙、抬后轮后前进到后支撑杆过 L2 边（模型支架 x=±280 算 173.5，留余量）
#define CLIMB_ADVANCE_REAR_MM      150.0f   // 上 L2“后移”阶段距离，mm；后支撑完成后继续前进落稳，现场标定
#define CLIMB_DOWN_EDGE_MM         150.0f   // 仅里程模式首段倒车距离，毫米，正值，增大则首次停车更晚
#define CLIMB_DOWN_REAR_DRIVE_MM   180.0f   // 仅里程模式后轮出边追加距离，毫米，正值，增大则下放前倒得更远
#define CLIMB_DOWN_FRONT_DRIVE_MM  360.0f   // 前轮出边参考距离，毫米，正值，增大则里程模式倒得更远，需实测
#define CLIMB_DOWN_FRONT_OFF_MM    150.0f   // 前支撑退出参考距离，毫米，正值，增大则里程模式倒得更远，需实测

/*============================== 爬升触发 ==============================*/
#define CLIMB_MODE_STAIR           100      // B 拨杆 CH6，-100/0/+100；该档允许启动和确认爬升
#define CLIMB_ACTION_UP            (-100)   // C 拨杆 CH7，-100/0/+100；该档选择上楼，与下楼档不同
#define CLIMB_ACTION_DOWN          0        // C 拨杆 CH7，-100/0/+100；该档选择下楼，剩余一档保留

/*============================== 调车保护 ==============================*/
#define CLIMB_WHEEL_RX_MS            50U    // 四轮反馈有效期，ms，>0；缩短可更快识别掉线
#define CLIMB_MAX_GAP_MS             30U    // 控制更新最大间隔，ms，>1；调小更早因调度延迟停机
#define CLIMB_DRIVE_TIMEOUT_MS     6500U    // 单段行驶时限，ms，>最长段标称耗时；调大容许更慢行驶
#define CLIMB_NO_PROGRESS_MS        700U    // 无进展时限，ms，>0；增大可容忍更长的起步迟滞
#define CLIMB_PROGRESS_MM             5.0f  // 最小有效进展，mm，>0；增大更容易判为堵转
#define CLIMB_BACKSLIDE_MM           15.0f  // 允许从最远点回退的距离，mm，>0；减小更早停止
#define CLIMB_STOP_MM_S              12.0f  // 判停轮速及预升启动时四轮速度极差上限，毫米每秒，正值，减小使判停和直行要求更严
#define CLIMB_STILL_MS              100U    // 越边确认、静止启动和段末判停时间，毫秒，正值，增大可减轻惯性影响
#define CLIMB_ACCEL_MM_S2           500.0f  // 行驶目标加速度，mm/s²，>0；降低可缓和起步
#define CLIMB_DECEL_MM_S2           400.0f  // 行驶目标减速度，mm/s²，>0；降低可提前减速
#define CLIMB_CREEP_MM_S             40.0f  // 末段最低速度，mm/s，(0,行驶限速]；降低可减少过冲
#ifndef CLIMB_STEP_CONFIRM
#define CLIMB_STEP_CONFIRM            0U    // 一为逐段确认，零为默认衔接，两档遥控下楼均需逐段确认
#endif
