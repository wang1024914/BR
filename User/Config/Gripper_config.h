#ifndef _GRIPPER_CONFIG_H_
#define _GRIPPER_CONFIG_H_

/* Sky_gripper 控制层的行为参数。
 * 几何/限幅（276.46 mm/rev、280/140 mm、3 A、11.232 rad/s）在 Motor_config.h 的
 * 夹爪角色里，这里只放目标、回零阈值和遥控时序。 */

/*============================== ID3 前伸寻端与回缩 ==============================*/
#define SKY_EXTENSION_SEEK_SPEED_RAD_S    2.4f                                    // 固定前伸寻端速度，rad/s，0..电机速度上限；增大可缩短寻端时间
#define SKY_EXTENSION_RETRACT_MM          75.0f                                   // 前挡块起算的回缩量，mm，0..80（不含 80），增大会减小横杆间隙
#define SKY_EXTENSION_TOL_MM              0.5f                                    // 回缩到位误差，mm，>0，减小会收紧到位判定
#define SKY_EXTENSION_MAX_MM              209.0f                                  // 单次前伸行程上限，mm，>0，206 mm 全行程留 3 mm 测量余量，减小会提前停机
#define SKY_EXTENSION_TIMEOUT_MS          15000U                                  // 前伸或回缩单程时限，ms，>0，缩短可提前停机，需覆盖全程
#define SKY_EXTENSION_MIN_FORWARD_MM      1.0f                                    // 允许判定前端前的最小净前伸，mm，>0 且小于全行程；增大可过滤更多起步窜动，也需要离前挡块更远才能启动
#define SKY_EXTENSION_STALL_MS            200U                                    // 受阻观察时间，ms，>0，增大可过滤短暂停顿
#define SKY_EXTENSION_STALL_SPEED_RAD_S   0.05f                                   // 静止速度上限，rad/s，>=0，增大会放宽静止判定
#define SKY_EXTENSION_STALL_DELTA_MM      0.20f                                   // 静止窗口内相对窗口起点的位移上限，mm，>0，增大可容忍更多齿隙抖动
#define SKY_EXTENSION_STALL_CURRENT_A     0.30f                                   // 正向平均反馈电流下限，A，0..M3508_SEEK_CURRENT_LIMIT_A，减小更易判受阻

/*============================== 夹取目标 ==============================*/
#define SKY_GRIPPER_CLOSE_SPEED_SCALE     1.30f                                   // ID2 闭合速度倍率，无量纲，>0，1 为原速，增大可加快闭合，过高会增大接触冲击
#define SKY_GRIPPER_GRIP_CLOSURE_MM       124.0f                                  // 夹取目标收缩量，mm，0..140；增大可增加夹持预压，压到底应回调
#define SKY_GRIPPER_OPEN_CLOSURE_MM       1.0f                                    // 张开目标收缩量，单位 mm；离张开硬限位留 1 mm，别设 0 免得一直顶限位
#define SKY_GRIPPER_AUTO_HOME_ON_START    1U                                      // 上电自动回零并张开，1 开启/0 关闭；确认方向后启用

/*============================== 回零 ==============================*/
#define SKY_GRIPPER_HOME_SPEED_RAD_S      1.0f                                    // 回零时向张开方向的速度，单位 rad/s；太大撞限位冲击大，太小回零慢
#define SKY_GRIPPER_HOME_STALL_CURRENT_A  0.8f                                    // 回零堵转电流阈值，单位 A；超过它且速度接近 0 认为顶到限位
#define SKY_GRIPPER_HOME_STALL_SPEED_RAD_S 0.1f                                   // 回零堵转速度阈值，单位 rad/s；低于它认为机构已经停住
#define SKY_GRIPPER_HOME_STALL_MS         150U                                    // 回零堵转持续时间，单位 ms；太小会误判加速段
#define SKY_GRIPPER_HOME_TIMEOUT_MS       6000U                                   // 回零总超时，单位 ms；超时进 FAULT，防止机构卡死时一直转
#define SKY_GRIPPER_HOME_WRONG_DIR_REV    0.02f                                   // 回零方向判反阈值，单位 rev；位置反向增大超过它就判方向配反

/*============================== 运动与夹持判定 ==============================*/
#define SKY_GRIPPER_MOVE_TIMEOUT_MS       3000U                                   // 运动超时，ms，>0；增大会延长卡滞前允许的运行时间
#define SKY_GRIPPER_STALL_CURRENT_A       0.8f                                    // 闭合方向平均电流门槛，A，0..3；降低更容易判夹紧，也易误判空夹
#define SKY_GRIPPER_HOLD_CURRENT_A        0.50f                                   // 已夹紧且位置在死区内的保持判据，A，0..夹紧门槛；降低可减少误停，也可能漏判滑脱
#define SKY_GRIPPER_STALL_SPEED_RAD_S     0.1f                                    // 静止速度门槛，rad/s，>0；增大会更容易判停转
#define SKY_GRIPPER_STALL_MS              300U                                    // 夹紧和保持检测窗口，ms，>0；增大可平滑波动，也会延迟失夹检测
#define SKY_GRIPPER_STALL_IGNORE_MS       200U                                    // 启动忽略堵转时间，ms，>=0；增大可避开加速段
#define SKY_GRIPPER_STALL_MIN_CLOSURE_MM  50.0f                                   // 正常夹持最小收缩量，mm，0..140；小于此量堵转判故障
#define SKY_GRIPPER_HOLD_PRELOAD_A        1.7f                                    // 夹紧确认后速度环预置电流下限，A，0..3；增大可提高起始夹持力，也会增加发热
#define SKY_GRIPPER_HOLD_WARN_MS          300000U                                 // 长时保持提示门槛，ms，>0；仅上报，不自动松开

/*============================== 遥控（ELRS/CRSF） ==============================*/
#define SKY_RC_ACTION_WINDOW_MS           300U                                    // 夹取、放置、塔上取块短按有效期，ms，>0；增大可更早按下，换档或失联取消
#define SKY_RC_FRAME_TIMEOUT_MS           100U                                    // 遥控帧超时，单位 ms，>0；超时取消拾取并让 ID1 锁在当前角度

#define SKY_RC_HIGH_GEAR                  3                                       // 三档解码值，1..3；3 对应 +100，用于 B 按下和五色石模式判断
#define SKY_RC_FLIP_FORWARD_SIGN          1                                       // 手动前翻方向，+1/-1；改为 -1 对调 A/B 的物理转向，不影响拾取补偿
#define SKY_FLIP_90_COUNTS                73728                                   // ID1 手动翻转 90° 的转子计数，>0；P36 为 8192×36/4，增大多转，180° 用两倍
#define SKY_RC_PICKUP_MODE_GEAR           2                                       // 通道6档位，1..3 对应 -100/0/100；2 选天空夹爪模式
#define SKY_RC_PICKUP_ACTION_GEAR         1                                       // 通道7档位，1..3 对应 -100/0/100；1 选夹取天空方块
#define SKY_RC_PLACE_ACTION_GEAR          2                                       // 通道7中档，遥控输出 0，按 C 放置天空方块
#define SKY_RC_ACTION_PRESSED_THRESHOLD   0                                       // 通道9按下门槛，归一化值 -100..100；大于此值视为按下

/*============================== DM4310 夹爪轴旋转 ==============================*/
#define SKY_WRIST_MOTOR_MIN_RAD           (-1.02f)                                // 4310 输出轴软限位下界，rad；包含最新拾取角 -0.993381，距此前实测机械端点约 0.10 rad
#define SKY_WRIST_MOTOR_MAX_RAD           1.03094733f                             // 输出轴绝对角上界，rad；用户确认采用第一端标定值，增大可能越过机械端点
#define SKY_WRIST_STARTUP_RAD             SKY_WRIST_MOTOR_MAX_RAD                 // 上电目标，电机坐标 rad，范围 MIN..MAX；默认朝第一端运动，调小会远离第一端
#define SKY_WRIST_SPEED_LIMIT_RAD_S       0.75f                                  // 4310 输出轴目标斜坡速度，rad/s；调小更柔和，调大动作更快
#define SKY_WRIST_STARTUP_SPEED_RAD_S     1.75f                                  // 4310 初始化输出轴目标速度，rad/s，>0；仅上电转第一端使用，增大初始化更快
#define SKY_WRIST_MIT_KP                  28.0f                                  // MIT 位置比例增益，0..500；相比15提高50%，相同偏差下恢复力矩更大，过大可能振荡
#define SKY_WRIST_MIT_KD                  1.2f                                   // MIT 速度阻尼增益，0..5；增大可抑制振荡但可能使运动迟缓
#define SKY_WRIST_TORQUE_FF_NM            0.0f                                   // MIT 前馈扭矩，N·m，绝对值不超过读回 T_MAX；先保持 0
#define SKY_WRIST_GEAR_MOTOR_TEETH        30.0f                                  // 电机主动齿轮齿数；外齿轮比换动后同步调整
#define SKY_WRIST_GEAR_OUTPUT_TEETH       24.0f                                  // 夹爪轴从动齿轮齿数；外齿轮比换动后同步调整
#define SKY_WRIST_GEAR_DIRECTION          (-1.0f)                                // 外啮合方向系数，-1 表示夹爪轴与电机输出反向；内啮合才改 +1

#endif
