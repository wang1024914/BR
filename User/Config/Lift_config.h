#ifndef LIFT_CONFIG_H
#define LIFT_CONFIG_H

/*============================== 4340P 通信 ==============================*/
#define SKY_LIFT_CAN_INDEX             0U              // 逻辑 CAN，0=CAN1；修改须与接线一致
#define SKY_LIFT_ESC_ID                6U              // 命令 ID，1..2047；当前实测为 6
#define SKY_LIFT_FEEDBACK_ID           0x16U           // 反馈 ID，0..2047；当前实测为 22
#define SKY_LIFT_PERIOD_MS             10U             // 控制/查询周期，ms；减小增加总线负载
#define SKY_LIFT_OFFLINE_MS            250U            // 位置/状态反馈超时，ms；过期锁定故障
#define SKY_LIFT_ENABLE_TIMEOUT_MS     1000U           // 等待使能确认时间，ms；超时禁止继续回零
#define SKY_LIFT_READY_TIMEOUT_MS      10000U          // 上电等待有效参数/位置时间，ms；超时锁定故障

/*============================== 上电寻上限，再降软件低位 ==============================*/
#define SKY_LIFT_SPEED_RAD_S           60.0f            // 电机输出轴目标速度，rad/s，0..V_MAX；增大运动更快
#define SKY_LIFT_ACCEL_RAD_S2          13.0f            // 正常升降加速度，rad/s²，>0；减小起停更柔和
#define SKY_LIFT_TORQUE_LIMIT_NM       5.0f            // 总力矩指令限幅，N·m，0..T_MAX；不是固定持续输出，增大可提高提升力及碰限位作用力
#define SKY_LIFT_HOME_SPEED_RAD_S      48.0f           // 上电寻顶速度上限，rad/s，>0；降低可减小碰顶冲击
#define SKY_LIFT_HOME_ACCEL_RAD_S2     12.0f           // 寻顶加速度，rad/s²，>0；减小会放缓寻顶起步
#define SKY_LIFT_HOME_KP_NM_RAD        100.0f          // 寻顶位置比例增益，N·m/rad，>0；增大可提高寻顶推力，仍受寻顶限幅约束
#define SKY_LIFT_HOME_TORQUE_LIMIT_NM  3.5f            // 上电寻顶力矩上限，N·m，0..总限幅；降低可减小顶住时的推力
#define SKY_LIFT_KP_NM_RAD             70.0f           // 正常升降位置比例增益，N·m/rad，>=0；增大更硬，总力矩仍受限
#define SKY_LIFT_KD_NM_RAD_S           1.2f            // 速度阻尼，N·m/(rad/s)，>=0；增大抑制速度偏差
#define SKY_LIFT_MAX_LEAD_RAD          0.04f           // 目标领先实测位置上限，rad，>0；防止堵转时积累远距离指令
#define SKY_LIFT_OVERSPEED_RATIO       1.6f            // 抑制顺向驱动的速度门槛倍数，>=1；不是独立硬件限速
#define SKY_LIFT_TOP_TO_LOW_RAD        18.51617194f    // 从物理上端到软件低位的输出轴转角，rad，>0；=16.03910065-(-2.47707129)，增大会降得更低
#define SKY_LIFT_LOW_TOL_RAD           0.015f          // 升降位置到位容差，rad，>0；减小要求更精确
#define SKY_LIFT_SETTLE_MS             500U            // 上电回零后低位判稳时间，ms，>0；减小更早结束初始化
#define SKY_LIFT_FEEDBACK_SETTLE_MS     20U             // 动作切换的低速观测窗口，ms，>=控制周期；增大可过滤瞬时低速
#define SKY_LIFT_CAPTURE_RAD           0.030f          // 正常升降柔和接管范围，rad，>=到位容差；增大可更早退出运动斜坡
#define SKY_LIFT_APPROACH_RAD          0.25f           // 正常升降的慢速接近范围，rad，>=接管范围；增大则更早减速
#define SKY_LIFT_APPROACH_RAD_S        0.25f           // 正常升降末段目标速度上限，rad/s，>0；减小可减少末段来回纠偏
#define SKY_LIFT_HOLD_KP_NM_RAD         30.0f           // 保持比例增益，N·m/rad，>=0；降低减少来回纠偏，过低会增加负载偏差
#define SKY_LIFT_HOLD_KD_NM_RAD_S       2.0f            // 保持速度阻尼，N·m/(rad/s)，>=0；使用滤波速度，增大增强阻尼
#define SKY_LIFT_HOLD_KI_NM_RAD_S       10.0f           // 保持积分增益，N·m/(rad·s)，>=0；缓慢补偿载荷，过大会产生慢速振荡
#define SKY_LIFT_HOLD_I_LIMIT_NM       3.5f            // 保持积分限幅，N·m，0..总力矩限幅；增大允许补偿更大载荷
#define SKY_LIFT_HOLD_DEADBAND_RAD     0.002f          // 保持位置死区，rad，0..到位容差；区内不积分、不作比例纠偏，仍保留负载支撑力矩
#define SKY_LIFT_VELOCITY_FILTER_MS    40.0f           // 保持速度滤波时间常数，ms，>=0；增大减少反馈噪声但增加滞后
#define SKY_LIFT_SETTLE_SPEED_RAD_S    0.06f           // 到位速度上限，rad/s，>0；落座用实测速度，其余用滤波速度，调大更早判稳
#define SKY_LIFT_SETTLE_TIMEOUT_MS     10000U          // 柔和保持收敛超时，ms，>0；超时锁定故障，不重新进入往返追赶
#define SKY_LIFT_STALL_WINDOW_MS       300U           // 堵转判定窗口，ms；顶住至少此时间后判断
#define SKY_LIFT_STALL_DELTA_RAD       0.015f          // 窗口内最大位置波动，rad，>=0；容许碰顶弹性振动，过大可能误判慢速卡滞
#define SKY_LIFT_STALL_TORQUE_RATIO    0.80f           // 高力矩门槛比例，0..1；基于当前增益/速度可输出力矩计算，避免上限增大后门槛不可达
#define SKY_LIFT_STALL_LOADED_RATIO    0.80f           // 窗口中高力矩时间占比，0..1；允许短暂回落，减小更容易判定接触
#define SKY_LIFT_STALL_MIN_SAMPLES     10U             // 每窗口最少新位置样本，>=2；防止重复使用旧位置数据判为堵转
#define SKY_LIFT_HOME_TORQUE_FRESH_MS  (2U * SKY_LIFT_PERIOD_MS) // 寻顶反馈力矩最大年龄，ms，1..离线超时；增大可容忍掉帧
#define SKY_LIFT_CONTACT_PROGRESS_RAD  0.030f           // 每窗口未推进判据上限，rad，>0；同时不超过目标速度理论行程的10%，避免低速误判
#define SKY_LIFT_HOME_CREEP_RAD_S      0.5f            // 高阻时的窗口平均推进速度上限，rad/s，>0；增大会更早识别慢速卡滞
#define SKY_LIFT_CONTACT_TIMEOUT_MS    3000U           // 未确认到顶时持续高阻且慢速推进，或未推进的超时，ms；到时停止寻顶
#define SKY_LIFT_HOME_TIMEOUT_MS       120000U         // 寻上端最长时间，ms；超时停在当前处并报故障，不建立上限
#define SKY_LIFT_HOME_MAX_RAD          60.0f           // 寻上端最大探索转角，rad；覆盖当前机械行程，超出报故障
#define SKY_LIFT_DESCEND_TIMEOUT_MS    60000U          // 下降最长时间，ms；超时停止推进并报故障

#endif
