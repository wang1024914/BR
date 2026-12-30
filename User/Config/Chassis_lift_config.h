#pragma once

/*============================== 四角升降 ==============================*/
#define LIFT_TRAVEL_MM       314.0f  // 底盘机械行程，mm，>0；减小会限制最高目标
#define LIFT_MM_PER_RAD       27.5f  // 55π mm/rev 换算，mm/rad；传动改变时重测
#define LIFT_FRONT_SPEED_MM_S 250.0f // 前组限速，毫米每秒，正值，增大可加快单组动作，共同升降取前后较小值
#define LIFT_REAR_SPEED_MM_S  200.0f // 后组限速，毫米每秒，正值，调低可降低后组及共同升降速度
#define LIFT_ACCEL_MM_S2     250.0f  // 起步加速度，mm/s²，>0；降低可放缓起步
#define LIFT_DECEL_MM_S2     200.0f  // 轨迹减速度，mm/s²，(0,加速度]；降低会提前制动
#define LIFT_BRAKE_DELAY_S   0.035f  // 制动响应预留，s，>=0；增大提前减速
#define LIFT_PERIOD_MS           5U  // 控制周期，ms，>0；减小增加 CAN 负载
#define LIFT_FEEDBACK_MS        25U  // 反馈时限，ms，>控制周期；减小更早判失联
#define LIFT_START_LEAD_MM     1.2f  // 轨迹目标领先最慢角的上限，毫米，正值，调小使快角更早等候慢角
#define LIFT_TIMEOUT_MS      45000U  // 单程时限，ms，>0；超时后请求零速
#define LIFT_SETTLE_MS         250U  // 四角连续到位时间，ms，>0；增大使保持接管更晚
#define LIFT_SETTLE_RAD_S     0.10f  // 判稳时滤波速度上限，rad/s，>0；增大可容忍更多测速波动
#define LIFT_SETTLE_SPAN_MM   0.15f  // 判稳窗口内单角高度极差，mm，0..到位容差；减小要求更平稳
#define LIFT_MAX_SKEW_MM       6.0f  // 允许高度差，毫米，正值，共同升降比较四角，其余比较组内左右，调小更早停机
#define LIFT_TOL_MM            1.0f  // 目标到位容差，mm，>0；四角均须进入范围
#define LIFT_SPEED_ALPHA       0.25f // 运动和保持共用速度低通系数，0..1；减小可提高滤波强度
#define LIFT_MAX_TORQUE_NM     4.0f  // 单轴转矩限制，N·m，0..17；增大提高可用推力
#define LIFT_ARM_TIMEOUT_MS 1000U    // 使能反馈等待，ms，>0；超时取消起步

/*============================== RS02 内部速度环 ==============================*/
#define LIFT_SPEED_CURRENT_A   4.0f  // 速度环电流限制，A，(0,23]；增大提高承载能力
#define LIFT_SPEED_KP_S        3.0f  // 高度误差到速度的增益，1/s，>0；增大跟随更快
#define LIFT_SPEED_TRIM_MM_S   2.0f  // 单角纠偏速度限幅，mm/s，>0；减小可缓和纠偏
#define LIFT_HOLD_BAND_MM      0.1f  // 零速保持死区，mm，0..到位容差；增大减少微调
#define LIFT_CAN_TIMEOUT_MS    100U  // 电机 CAN 超时，ms，>反馈时限；减小缩短失联等待
