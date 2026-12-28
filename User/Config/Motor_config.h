#ifndef _MOTOR_CONFIG_H_
#define _MOTOR_CONFIG_H_

/* 电机参数与电机表。Device/Motor 只读这里，不在驱动里硬编码。
 * 新增参数请沿用下方格式：按功能分组、用分隔线隔开、数值与注释对齐，
 * 注释里写清单位、取值范围以及修改后会产生什么效果。 */

#include "m2006.h"

/*============================== 灵足 RS02 私有协议 ==============================*/
#define RS02_CAN_BUS_INDEX              2U                                        // 逻辑总线，0/1/2 对应 CAN1/2/3；接线后按实际端口修改
#define RS02_HOST_ID                    0xFDU                                     // 主机 ID，0~254；修改后只接收发往该地址的反馈
#define RS02_MOTOR_IDS                  {1U, 2U, 3U, 4U}                          // 四台电机的 CAN ID，1~254 且互异；按上位机设定填写，修改不会给电机改号
#define RS02_RX_SLOTS                   4U                                        // 记录不同电机 ID 的数量，1..254；增大可同时观察更多电机
#define RS02_RX_TIMEOUT_MS              500U                                      // 反馈有效期，ms，>0；增大可容忍更长的上报间隔

/*============================== 大疆电机输出量程 ==============================*/
#define M2006_OUTPUT_MAX                10000.0f                                  // M2006 + C610 原始电流上限，±10000 对应满量程 ±10 A；新 M2006 驱动按 A 限幅，这里只作为原始值兜底
#define M3508_OUTPUT_MAX                16384.0f                                  // M3508 + C620 电调的电流指令上限，±16384 对应满量程；速环 PID 的输出限幅用它
#define GM6020_OUTPUT_MAX               25000.0f                                  // GM6020 的电压指令上限，单位 mV，±25000 对应 ±25V；用位置环直驱时按实际供电电压下调

/*============================== DM4310-2EC V1.2 通信参数 ==============================*/
#define DM4310_V12_CAN_BUS_INDEX        0U                                        // DM4310 所在逻辑 CAN，0=CAN1/CN5、1=CAN2/CN4、2=CAN3/CN6；按实际接线修改
#define DM4310_V12_ESC_ID               3U                                        // DM4310 命令 ID，0..0x7FF；本机只读确认是 3，修改后须同步电机参数
#define DM4310_V12_MST_ID               0U                                        // DM4310 反馈 ID，0..0x7FF；本机读回是 0，修改后须同步电机参数
#define DM4310_V12_REQUIRED_MODE        1U                                        // 允许控制的模式，1=MIT；实测电机当前为 MIT，模式不一致时驱动拒绝运动命令
#define DM4310_V12_OFFLINE_TIMEOUT_MS   150U                                      // 反馈超时，单位 ms；超过后取消控制并发失能帧，增大可容忍更低反馈频率
#define DM4310_V12_PARAMETER_POLL_MS    10U                                       // 六项轮询，绝对角约每60 ms更新；单项读取周期，单位 ms；缩小可更快检测状态但会增加 CAN 总线负载
#define DM4310_V12_COMMAND_PERIOD_MS    10U                                       // MIT 指令发送周期，单位 ms；缩小响应更快但增加总线负载

/*============================== M2006 公共参数 ==============================*/
#define M2006_CAN_BUS_INDEX             1U                                        // M2006 逻辑 CAN 总线，0=FDCAN1(CN5)/1=FDCAN2(CN4)/2=FDCAN3(CN6)；当前两台 2006 接 CN4，改成别的口前先确认 24V 供电是否跟着换
#define M2006_ESC_TYPE                  0U                                        // 电调型号，0=C610（±10 A）/1=C620（±20 A）；M2006 通常配 C610，改成 1 前确认电流量程和温度字段
#define M2006_GEAR_RATIO                36.0f                                     // P36 默认减速比（ID1 单独配置）；换减速箱才改，改错会让 rev/rad/s 全部按错误比例缩放
#define M2006_TORQUE_CONST_NM_PER_A     0.30f                                     // 输出轴转矩常数，单位 N·m/A；只用于 torque_nm 估算，建议实测标定
#define M2006_OFFLINE_TIMEOUT_MS        100U                                      // 反馈超时判定，单位 ms；超过后强制 0 电流并清 PID，总线负载高或帧率低时可加大

/*============================== M2006 速度环 PID（两台共用） ==============================*/
/* 控制任务固定 1 kHz 调用，所以积分增益是“每 1 ms”的量，不要直接抄 Mt_2006 里按秒标定的 ki。 */
#define M2006_SPEED_KP                  2.0f                                      // 速度环比例，输出 A / (rad/s)；从小往大加，出现啸叫就减
#define M2006_SPEED_KI                  0.01f                                     // 速度环积分，每 1 ms 累加一次；太大低速抖动，太小稳态有差
#define M2006_SPEED_KD                  0.0f                                      // 速度环微分；BR 的 PID 没有微分滤波，默认 0，确需 D 先加滤波

/*============================== ID1 角度关节（M2006_ROLE_ANGLE） ==============================*/
#define M2006_ANGLE_GEAR_RATIO          36.0f                                     // ID1 M2006 P36 标称减速比，转子圈/输出圈，>0；增大会提高同一角度指令对应的转子圈数
#define M2006_ANGLE_DEFAULT_MODE        M2006_MODE_ANGLE                          // 上电控制模式；角度关节固定 ANGLE（单圈、走最短路径），不要改成 POSITION
#define M2006_ANGLE_DIRECTION           1                                         // 安装方向，+1/-1；给正角度机构反着转就改成 -1
#define M2006_ANGLE_START_ENABLED       0U                                        // 驱动初始使能，0/1；测试固件由夹爪控制在 CAN 反馈在线后使能自锁
#define M2006_ANGLE_CURRENT_LIMIT_A     5.0f                                      // 角度环电流限幅，单位 A；C610 持续 10 A，关节负载大再往上加，注意发热
#define M2006_ANGLE_SPEED_LIMIT_RAD_S   6.0f                                      // ID1 手动翻转和自动调平速度上限，rad/s，>0；减小可降低翻转冲击
#define M2006_ANGLE_DEADBAND_RAD        0.012f                                     // ID1 角度外环死区，rad，>=0；增大可减少小角度来回纠偏，内环继续保持
#define M2006_ANGLE_POSITION_LIMIT_ENABLE 0U                                      // 位置软限位开关，1 启用/0 关闭；ANGLE 模式不使用，保持 0
#define M2006_ANGLE_POSITION_MIN_REV    (-10.0f)                                  // 位置软限位下限，单位 rev；仅 POSITION 模式且开关为 1 时生效
#define M2006_ANGLE_POSITION_MAX_REV    10.0f                                     // 位置软限位上限，单位 rev；仅 POSITION 模式且开关为 1 时生效
#define M2006_ANGLE_POSITION_DEADBAND_REV 0.0f                                    // 位置环死区，单位 rev；ANGLE 模式不使用，保持 0
#define M2006_ANGLE_MM_PER_OUTPUT_REV   0.0f                                      // 直线换算 mm/rev；角度关节不用 mm 接口，保持 0
#define M2006_ANGLE_POSITION_KP         4.0f                                      // 位置环比例，输出 (rad/s)/rev；ANGLE 模式不使用
#define M2006_ANGLE_POSITION_KI         0.0005f                                   // 位置环积分，每 1 ms；ANGLE 模式不使用
#define M2006_ANGLE_POSITION_KD         0.0f                                      // 位置环微分，每 1 ms；ANGLE 模式不使用
#define M2006_ANGLE_KP                  8.0f                                      // 角度环比例，输出 (rad/s)/rad；越大越硬，太大在 ±pi 附近振荡
#define M2006_ANGLE_KI                  0.00025f                                   // ID1 角度环积分，每 1 ms；减小可降低微动累积和过冲
#define M2006_ANGLE_KD                  0.0f                                      // 角度环微分，每 1 ms；BR 的 PID 无微分滤波，保持 0

/*============================== ID2 夹爪（M2006_ROLE_GRIPPER） ==============================*/
#define M2006_GRIPPER_DEFAULT_MODE      M2006_MODE_POSITION                       // 上电控制模式；夹爪固定 POSITION（多圈位置），回零后 position 0 = 完全张开
#define M2006_GRIPPER_DIRECTION         1                                         // 安装方向，+1/-1；正位置应为收缩方向，反了改成 -1
#define M2006_GRIPPER_START_ENABLED     0U                                        // 上电是否立即使能，1 是/0 否；夹爪由上层 Home 时再使能，首次上板保持 0
#define M2006_GRIPPER_CURRENT_LIMIT_A   3.0f                                      // 夹爪电流限幅，单位 A；3.0 A 是 2006 额定，长时堵转保持必须测温升
#define M2006_GRIPPER_SPEED_LIMIT_RAD_S 11.232f                                   // ID2 张开及普通定位的基准限速，rad/s，>0，增大也会提高闭合基准
#define M2006_GRIPPER_CLOSE_MAX_RAD_S   13.4784f                                  // ID2 正向定位硬限幅，rad/s，>=基准限速，增大允许更快闭合，冲击也更大
#define M2006_GRIPPER_CLOSURE_MM_PER_REV 276.46f                                  // 夹爪间距每转变化量，单位 mm/rev；22T 模数 2 双齿条 = 2*pi*2*22，换机构才改
#define M2006_GRIPPER_OPEN_GAP_MM       280.0f                                    // 完全张开时的名义间距，单位 mm；回零后按实际测量值填
#define M2006_GRIPPER_MECH_MIN_GAP_MM   140.0f                                    // 机械最小间距，单位 mm；只作参考，不参与限幅计算
#define M2006_GRIPPER_SOFT_MIN_GAP_MM   140.0f                                    // 软件允许的最小名义间距，单位 mm；当前与机械最小一致，余量为 0，改大更安全
#define M2006_GRIPPER_MAX_CLOSURE_MM    140.0f                                    // 最大收缩量，单位 mm；= OPEN_GAP - SOFT_MIN_GAP，决定位置软限位上限
#define M2006_GRIPPER_POSITION_LIMIT_ENABLE 1U                                    // 位置软限位开关，1 启用/0 关闭；夹爪必须为 1，防止越过机械行程
#define M2006_GRIPPER_POSITION_MIN_REV  0.0f                                      // 位置软限位下限，单位 rev；0 = 完全张开，负方向没有行程
#define M2006_GRIPPER_POSITION_MAX_REV  (M2006_GRIPPER_MAX_CLOSURE_MM / M2006_GRIPPER_CLOSURE_MM_PER_REV) // 位置软限位上限，单位 rev；由最大收缩量换算，约 0.5064 rev
#define M2006_GRIPPER_POSITION_DEADBAND_REV 0.003f                                // 位置环死区，单位 rev；约 0.83 mm 间距，太小会来回蹭
#define M2006_GRIPPER_MM_PER_OUTPUT_REV M2006_GRIPPER_CLOSURE_MM_PER_REV          // 直线换算 mm/rev；与间距换算同一个量，供 M2006_SetLinearMm 使用
#define M2006_GRIPPER_POSITION_KP       29.952f                                     // 位置环比例，输出 (rad/s)/rev；越大闭合越快，太大过冲
#define M2006_GRIPPER_POSITION_KI       0.003744f                                    // 位置环积分，每 1 ms；用于消静差，太大顶方块时过冲
#define M2006_GRIPPER_POSITION_KD       0.0f                                      // 位置环微分，每 1 ms；BR 的 PID 无微分滤波，保持 0
#define M2006_GRIPPER_ANGLE_KP          8.0f                                      // 角度环比例；POSITION 模式不使用，仅保证配置合法
#define M2006_GRIPPER_ANGLE_KI          0.0005f                                   // 角度环积分；POSITION 模式不使用
#define M2006_GRIPPER_ANGLE_KD          0.0f                                      // 角度环微分；POSITION 模式不使用
#define M2006_GRIPPER_ANGLE_DEADBAND_RAD 0.0f                                     // 角度死区，单位 rad；POSITION 模式不使用

/*============================== ID3 伸缩轴（M3508 P19 + C620） ==============================*/
#define M3508_EXTENSION_ID              3U                                        // CAN2 电调 ID，1..8 且不能重复，改动须同步电调
#define M3508_GEAR_RATIO                (3591.0f / 187.0f)                        // 转子圈/输出圈，>0，增大会减小换算出的速度和位移
#define M3508_MM_PER_OUTPUT_REV         (3.14159265f * 2.0f * 33.0f)              // 单齿条 mm/rev，π × 模数 × 齿数，>0，换齿轮后同步修改
#define M3508_TORQUE_CONST_NM_PER_A     0.80f                                     // 输出轴转矩常数，N·m/A，>0，增大只提高估算转矩
#define M3508_CURRENT_LIMIT_A           2.50f                                     // 伸缩电流上限，A，0..20；增大可提高推力，也会增大冲击和发热
#define M3508_SEEK_CURRENT_LIMIT_A      3.20f                                     // 寻端限流，A，0..20；实际取与伸缩总限流的较小值，增大会提高推力上限
#define M3508_SPEED_LIMIT_RAD_S         9.24f                                     // 伸缩基准限速，rad/s，>0，对应约 305 mm/s；增大也会提高放置前伸限速
#define M3508_PLACE_SPEED_SCALE         1.5f                                      // 普通放置前伸倍率，无量纲，>=1；1.5 对应 13.86 rad/s，增大将加大前端冲击
#define M3508_FORWARD_DECEL_RAD_S2      10.0f                                     // 加速前伸时的规划减速度，rad/s²，>0；调小会更早减速
#define M3508_POSITION_KP               30.0f                                     // 回缩位置环比例，(rad/s)/rev，>0，增大使减速开始得更晚
#define M3508_POSITION_DEADBAND_MM      0.35f                                     // 3508 位置外环死区，mm，0..回缩到位容差；增大可减少反复纠偏，内环继续保持
#define M3508_SPEED_KP                  0.75f                                     // 速度环比例，A/(rad/s)，>=0，增大会提高起步推力
#define M3508_SPEED_KI                  0.0015f                                    // 3508 速度环积分，每 1 ms，>=0；减小可减少保持时电流积累，过小会减弱低速跟随
#define M3508_OFFLINE_TIMEOUT_MS        10U                                       // 反馈超时，ms，>0，增大会延迟断线停机

/*============================== CAN2 共用电机表 ==============================*/
#define CAN2_GROUP_TX_DIV               2U                                        // 发送分频，1..255 个 1 ms 控制周期；增大降低总线占用，增加指令间隔
/* 格式 { CAN ID, 方向, 角色 }；ID1..3 为夹爪，ID4..7 由底盘使用。
 * 角色决定套用上面哪一组参数，新增电机时从 M2006_ROLE_* 里选。 */
#define M2006_MOTOR_TABLE \
{ \
    {1U, M2006_ANGLE_DIRECTION,   M2006_ROLE_ANGLE}, \
    {2U, M2006_GRIPPER_DIRECTION, M2006_ROLE_GRIPPER}, \
    {M3508_EXTENSION_ID, 1,       M2006_ROLE_EXTENSION}, \
}

#endif
