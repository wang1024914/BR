#ifndef PICKUP_CONFIG_H
#define PICKUP_CONFIG_H

#include <math.h>
#include "Lift_config.h"
#include "Gripper_config.h"

/*============================== 地面拾取 ==============================*/
#define SKY_PICKUP_EXTENSION_MM        (-SKY_EXTENSION_RETRACT_MM) // 夹取时的伸缩位置，mm，前端为 0，增大则更靠外
#define SKY_PICKUP_EXTENSION_TOL_MM    0.75f        // 夹取前的伸缩到位误差，mm，0..名义横杆间隙；增大可减少近目标等待，回缩容差另设
#define SKY_PICKUP_RETRACT_MM          126.0f       // 夹取位向里回缩距离，mm，0..131；增大更靠内，126 时距名义后挡块 5 mm
#define SKY_PICKUP_TILT_TRIM_DEG        1.9f          // 夹爪轴额外下倾角，°，当前软限位允许 0..1.9；增大使夹持点降低并向后移
#define SKY_PICKUP_WRIST_GRAB_RAD       (-0.993381f - SKY_PICKUP_TILT_TRIM_DEG * 0.01745329252f * SKY_WRIST_GEAR_OUTPUT_TEETH / SKY_WRIST_GEAR_MOTOR_TEETH) // 4310 拾取绝对角，rad，须在腕部软限位内；以原标定角为基准向下偏移
#define SKY_WRIST_HORIZONTAL_RAD        (-0.255034f)  // 4310 实测水平角，rad，腕部软限位内；增大则上移水平基准
#define SKY_PICKUP_LEVEL_TRIM_DEG       5.0f          // 夹爪轴回正微调，单位 °，正值上抬，0 恢复标定位置，换算后须在 4310 软限位内
#define SKY_PICKUP_WRIST_LEVEL_RAD      (SKY_WRIST_HORIZONTAL_RAD + SKY_PICKUP_LEVEL_TRIM_DEG * 0.01745329252f * SKY_WRIST_GEAR_OUTPUT_TEETH / SKY_WRIST_GEAR_MOTOR_TEETH) // 4310 目标绝对角，rad，增大则上抬
#define SKY_PICKUP_FLIP_RAD             ((SKY_WRIST_HORIZONTAL_RAD - SKY_PICKUP_WRIST_GRAB_RAD) * SKY_WRIST_GEAR_MOTOR_TEETH / SKY_WRIST_GEAR_OUTPUT_TEETH) // ID1 调平角，rad，正值逆时针；跟随拾取角，不计带载回正微调
#define SKY_PICKUP_TOP_MARGIN_RAD       ((SKY_LIFT_TOP_TO_LOW_RAD + 0.10f) * 0.5f)  // 距上端偏移，rad，0..总行程；取低位与原高位中点，增大则降低
#define SKY_PICKUP_HEIGHT_TOL_RAD       0.025f        // 拾取最终高度允许误差，rad，0..接管范围，增大可减小带载等待
#define SKY_PICKUP_SYNC_RISE_RAD        1.2f          // 夹紧后 4340P 实测上升行程，rad，>0 且小于剩余行程，增大则推迟回正和翻转
#define SKY_PICKUP_TILT_SPEED_RAD_S     1.5f          // 空爪下倾速度，rad/s，>0，增大缩短下倾时间，末段恢复普通速度
#define SKY_PICKUP_LEVEL_SPEED_RAD_S    1.10f         // 4310 带载回正速度，rad/s，>0，增大可加快回正，过快会触发跟踪偏差保护
#define SKY_PICKUP_TILT_SLOW_RAD        0.20f         // 下倾末段角度，rad，>0，增大则更早减速靠近拾取角
#define SKY_PICKUP_GRAB_TOL_RAD         0.035f        // 4310 角度到位误差，rad，>0；增大更易判定到位
#define SKY_RETRACT_SAG_RAD             0.010f        // 后缩前允许低于标定水平位的角度，rad，0..0.06；增大会减小越杆间隙
#define SKY_PICKUP_LEVEL_TOL_RAD        0.060f        // 带载回正容差，rad，0..上抬补偿角；增大可容忍更多静差，须确保能越杆
#define SKY_PICKUP_LEVEL_LEAD_RAD      0.075f       // 正向回正斜坡领先反馈的上限，rad，须小于积分停止阈值；调小更早等实测追上
#define SKY_PICKUP_LEVEL_SLOW_BAND_RAD 0.025f       // 接近领先上限时的减速范围，rad，0..领先上限；增大则更早减速
#define SKY_PICKUP_DRIFT_RAD            0.09f         // 停止积分补偿的偏差，rad，领先上限..停机门槛；调小会更早清除积分
#define SKY_PICKUP_DRIFT_MAX_RAD        0.12f         // 立即停机偏差，rad，>积分停止阈值；增大允许更大瞬时偏差
#define SKY_PICKUP_LEVEL_KI             4.0f          // 带载回正跟踪误差积分，N·m/(rad·s)，>=0；增大补偿更快，0关闭
#define SKY_PICKUP_LEVEL_LIMIT_NM       0.4f          // 额外补偿上限，N·m，0..T_MAX；增大可抵消更大负载
#define SKY_PICKUP_FLIP_TOL_RAD         0.04f         // ID1 角度到位误差，rad，>0；增大更易判定到位
#define SKY_PICKUP_STEP_TIMEOUT_MS      60000U        // 每个动作的最大等待时间，ms，>0；增大允许动作更慢
/*============================== 天空方块放置 ==============================*/
#define SKY_TOWER_CHASSIS_MM            260.0f       // 放置和塔上翻转共用底盘高度，mm，0..314；增大须重新标定落座高度
#define SKY_PLACE_APPROACH_RAD          0.10f        // 前伸时距上端偏移，rad，0..落座偏移；增大则降低越塔高度
#define SKY_PLACE_RAISE_SLOW_RAD        0.12f        // 4340P 放置上升末段慢行范围，rad，接管范围至正常慢速范围；减小会推迟减速
#define SKY_PLACE_SLOW_RAD              0.07f        // 4340P 落座慢速段，rad，接管范围至正常慢速范围；减小会推迟减速
#define SKY_PLACE_HIGH_TOL_RAD          0.030f       // 落座时高于目标的容差，rad，0..接管范围；增大可提前开爪，当前约 0.48 mm
#define SKY_PLACE_SETTLE_MS             30U          // 落座开爪判稳时间，ms，>位置反馈周期；减小可提前开爪
#define SKY_PLACE_OPEN_SPEED_SCALE      3.0f         // 放置张爪速度倍率，无量纲，>0，1 为原速；增大可缩短减速段，过大会增加末端冲击
#define SKY_PLACE_RELEASE_GAP_MM        260.0f       // 松爪回转名义开口，mm，须大于块宽且不超过全开间距；调小可提前回转，但会减小侧向余量
#define SKY_PLACE_RETURN_MM            SKY_PICKUP_EXTENSION_MM // 松爪后与下降同步的回缩目标，mm，-75..0；增大则回缩更少
#define SKY_PLACE_RETURN_TOL_MM         2.0f         // 放置回缩到位误差，mm，0..5；增大更易结束回缩，但会减小横杆余量
#ifndef SKY_PLACE_EXTENSION_MM
#define SKY_PLACE_EXTENSION_MM          0.0f         // 放置伸缩坐标，mm，-75..0；0 为最外侧，减小则向内
#endif
#define SKY_PLACE_EXTENSION_TOL_MM      2.0f         // 放置和塔上翻转前伸容差，mm，>0；增大可提前就地保持，减小可提高对位精度
#define SKY_PLACE_DROP_MM               (SKY_TOWER_CHASSIS_MM - 182.38f) // 从物理最高点到理论落座高度的下降量，mm，>0；182.38 为方块底面与塔顶齐平所需的底盘高度
#ifndef SKY_PLACE_LIFT_MM_PER_REV
#define SKY_PLACE_LIFT_MM_PER_REV       100.0f       // 4340P 输出轴每转对应的竖直行程，mm/rev，>0；5M × 20 齿，按同步带直传
#endif
#define SKY_LIFT_MM_TO_RAD(mm)          ((mm) * 6.28318530718f / SKY_PLACE_LIFT_MM_PER_REV) // 4340P 行程换算，mm 转 rad；每转行程增大时所需转角减小
#ifndef SKY_PLACE_TOP_MARGIN_RAD
#define SKY_PLACE_TOP_MARGIN_RAD        SKY_LIFT_MM_TO_RAD(SKY_PLACE_DROP_MM) // 距物理最高点的松爪转角，rad，前伸偏移..软件低位偏移
#endif
#ifndef SKY_PLACE_WRIST_RAD
#define SKY_PLACE_WRIST_RAD             SKY_PICKUP_WRIST_LEVEL_RAD // 放置水平角，rad，腕部软限位内；增大则上抬
#endif

/*============================== 塔上翻转 ==============================*/
#define SKY_TOWER_LOWER_SPEED_RAD_S     2.4f         // 4310 空爪落腕速度，rad/s，>0；增大可缩短落腕时间，末段仍慢行
#define SKY_TOWER_CLOSE_SPEED_SCALE     2.5f         // 塔上夹紧速度倍率，无量纲，>0；增大可缩短闭合减速段，仍受 ID2 限速约束
#define SKY_TOWER_TILT_DEG              40.0f        // 夹爪从水平向上转角，°，0..竖直角；增大则翻转空间增大
#define SKY_TOWER_RISE_RAD              1.2f         // 4340P 预抬量，rad，>0；增大则抬得更高，最高到前伸高度
#define SKY_TOWER_SYNC_RISE_MM          10.0f        // 4340P 实测预抬行程，mm，0..总预抬量；增大则推迟 4310 上转
#define SKY_TOWER_LIFT_SLOW_RAD         0.07f        // 预抬末段慢行范围，rad，接管范围至总预抬量；减小则推迟减速
#define SKY_TOWER_LIFT_MARGIN_RAD       fmaxf(SKY_PLACE_APPROACH_RAD, SKY_PLACE_TOP_MARGIN_RAD - SKY_TOWER_RISE_RAD) // 预抬后距上端的转角，rad，不小于前伸余量；调大预抬量会减小此值
#define SKY_TOWER_WRIST_RAD             (SKY_PLACE_WRIST_RAD + SKY_TOWER_TILT_DEG * 0.01745329252f * SKY_WRIST_GEAR_OUTPUT_TEETH / SKY_WRIST_GEAR_MOTOR_TEETH) // 4310 绝对角，rad，须在软限位内；随上抬角增大
#endif
