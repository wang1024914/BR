#ifndef _MOTOR_CONFIG_H_
#define _MOTOR_CONFIG_H_

/* 电机输出量程。电机驱动层（Device/Motor）和 PID 初始化（Alogorithm/pid.c）
 * 共同引用这里的常量，不要在业务代码里再写一遍数字。 */

/*============================== 大疆电机输出量程 ==============================*/
#define M2006_OUTPUT_MAX                10000.0f                                  // M2006 + C610 原始电流上限，±10000 对应满量程 ±10 A；新 M2006 驱动按 A 限幅，这里只作为原始值兜底
#define M3508_OUTPUT_MAX                16384.0f                                  // M3508 + C620 电调的电流指令上限，±16384 对应满量程；速环 PID 的输出限幅用它
#define GM6020_OUTPUT_MAX               25000.0f                                  // GM6020 的电压指令上限，单位 mV，±25000 对应 ±25V；用位置环直驱时按实际供电电压下调

/*============================== 底盘 M3508 速度环（1 ms） ==============================*/
// 手动平地前馈按左前、右前、左后、右后排列，零为关闭，逐轮带载标定。
#define CHASSIS_FEED_KV                 {0.0f, 0.0f, 0.0f, 0.0f}                  // 非负，每转每分对应的电流指令计数，增大提高匀速补偿
#define CHASSIS_FEED_KA                 {0.0f, 0.0f, 0.0f, 0.0f}                  // 非负，每秒每转每分对应的电流指令计数，增大加强加减速补偿

#define CHASSIS_SPEED_KP                10.0f                                     // 每转速误差的电流计数，正值，增大跟随更快
#define CHASSIS_SPEED_KI                0.02f                                     // 每拍每转速误差的电流计数，非负，增大消差更快
#define CHASSIS_SPEED_KD                0.0f                                      // 每拍差分增益，非负，增大易放大噪声
#define CHASSIS_SPEED_I_MAX             1500.0f                                   // 积分电流计数，非负，减小可减轻过冲
#define CHASSIS_SPEED_I_BAND_RPM        500.0f                                    // 每分钟转数，正值，减小可减少加速时积累
#define CHASSIS_SPEED_I_RESET_RPM       40.0f                                     // 每分钟转数，非负，增大可减小停车余力

/*============================== 灵足 RS02 私有协议 ==============================*/
#define RS02_CAN_BUS_INDEX              2U                                        // 逻辑总线，0/1/2 对应 CAN1/2/3；接线后按实际端口修改
#define RS02_HOST_ID                    0xFDU                                     // 主机 ID，0~254；修改后只接收发往该地址的反馈
#define RS02_MOTOR_IDS                  {1U, 2U, 3U, 4U}                          // 四台电机的 CAN ID，1~254 且互异；按上位机设定填写，修改不会给电机改号

/*============================== M2006 机械与限幅 ==============================*/
#define M2006_GEAR_RATIO                36.0f                                     // P36 减速比；换减速箱才改，改错会让 rev/rad/s 全部按错误比例缩放
#define M2006_TORQUE_CONST_NM_PER_A     0.30f                                     // 输出轴转矩常数，单位 N·m/A；只用于 torque_nm 估算，建议实测标定
#define M2006_CURRENT_LIMIT_A           8.0f                                      // 输出轴电流软限幅，单位 A；C610 可用 0~10，调大更有力但更容易过热
#define M2006_SPEED_LIMIT_RAD_S         50.0f                                     // 输出轴速度软限幅，单位 rad/s；位置/角度环的速度设定会被钳到这个范围
#define M2006_OFFLINE_TIMEOUT_MS        100U                                      // 反馈超时判定，单位 ms；超过后强制 0 电流；总线负载高或帧率低时可加大
#define M2006_POSITION_LIMIT_ENABLE     1U                                        // 位置软限位开关，1 启用/0 关闭；启用后目标被钳在 MIN/MAX 之间
#define M2006_POSITION_MIN_REV          (-10.0f)                                  // 位置软限位下限，单位输出轴圈数；按机构实际行程改
#define M2006_POSITION_MAX_REV          10.0f                                     // 位置软限位上限，单位输出轴圈数；按机构实际行程改
#define M2006_POSITION_DEADBAND_REV     0.002f                                    // 位置环死区，单位 rev；进入死区后速度设定清零，太大定位精度变差
#define M2006_ANGLE_DEADBAND_RAD        0.01f                                     // 角度环死区，单位 rad；进入死区后速度设定清零，太大定位精度变差
#define M2006_MM_PER_OUTPUT_REV         0.0f                                      // 输出轴每圈对应的直线位移，单位 mm/rev；0 表示不用 mm 接口，按机构标定后填

/*============================== M2006 总线与电机表 ==============================*/
#define M2006_CAN_BUS_INDEX             0U                                        // M2006 逻辑 CAN 总线，0=CAN1/1=CAN2/2=CAN3；必须与实际接线一致
#define M2006_MOTOR_TABLE               {{1U, 1}}                                 // 电机表，格式 { CAN ID, 方向 }；方向 +1/-1，ID 1~8 不能重复，最多 8 台
#define M2006_ESC_TYPE                  0U                                        // 电调型号，0=C610（±10 A）/1=C620（±20 A）；M2006 通常配 C610
#define M2006_DEFAULT_MODE              0U                                        // 上电默认模式，0=电流/1=速度/2=位置/3=角度；对应 M2006_Mode_e
#define M2006_START_ENABLED             0U                                        // 上电是否立即使能，1 使能/0 失能；调试阶段保持 0，确认方向后再打开

/*============================== M2006 闭环 PID ==============================*/
/* 控制任务固定 1 kHz 调用，所以积分增益是“每 1 ms”的量，不要直接抄 Mt_2006 里按秒标定的 ki。 */
#define M2006_SPEED_KP                  2.0f                                      // 速度环比例，输出 A / (rad/s)；从小往大加，出现啸叫就减
#define M2006_SPEED_KI                  0.01f                                     // 速度环积分，每 1 ms 累加一次；太大低速抖动，太小稳态有差
#define M2006_SPEED_KD                  0.0f                                      // 速度环微分；BR 的 PID 没有微分滤波，默认 0，确需 D 先加滤波
#define M2006_POSITION_KP               4.0f                                      // 位置环比例，输出 (rad/s) / rev；越大定位越快，越大越容易过冲
#define M2006_POSITION_KI               0.0005f                                   // 位置环积分，每 1 ms 累加一次；用于消静差，太大过冲
#define M2006_POSITION_KD               0.0f                                      // 位置环微分；默认 0，原因同速度环
#define M2006_ANGLE_KP                  8.0f                                      // 角度环比例，输出 (rad/s) / rad；越大越硬，太大在 ±pi 附近振荡
#define M2006_ANGLE_KI                  0.0005f                                   // 角度环积分，每 1 ms 累加一次；用于消静差
#define M2006_ANGLE_KD                  0.0f                                      // 角度环微分；默认 0，原因同速度环

#endif
