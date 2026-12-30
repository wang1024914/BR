#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

/* 板级与调试参数。这里只放可调参数，不写逻辑。
 * 新增参数请沿用下方格式：按功能分组、用分隔线隔开、数值与注释对齐，
 * 并在注释里写清单位、取值范围以及修改后会产生什么效果。 */

#include "usart.h"
#include "bsp_can.h"

/*============================== 调试串口 ==============================*/
#define DEBUG_UART_HANDLE               (&huart1)                                 // 调试日志输出串口；改成 &huart2/&huart3/&huart6/&huart10 前先确认该串口已在 main.c 里初始化
#define DEBUG_UART_TIMEOUT_MS           20U                                       // 单次阻塞发送超时，单位 ms；115200 下约可发 200 字节，调大可容忍更低速率的调试串口

/*============================== 调试任务心跳 ==============================*/
#define DEBUG_BANNER_ENABLE             0U                                        // 上电横幅开关，1 输出/0 关闭；USART1 被 VOFA+ 占用时关闭，避免文字混进 JustFloat 帧
#define DEBUG_HEARTBEAT_ENABLE          0U                                        // 心跳日志开关，1 输出/0 关闭；关闭后 DebugTask 仍按周期空转，不影响调度验证
#define DEBUG_HEARTBEAT_PERIOD_MS       1000U                                     // 心跳日志间隔，单位 ms；必须不小于 Application/freertos_start.c 里的 DEBUG_TASK_PERIOD_MS

/*============================== 调车输入 ==============================*/
#define RC_FRAME_TIMEOUT_MS             100U                                      // 有效通道帧超时，ms，>0；缩短可更早停止，须覆盖正常帧间隔
#define RC_STICK_DEADBAND               16                                        // 摇杆回中半宽，CRSF 计数，建议 0~30；增大可吸收中位漂移，也会忽略更小的推杆动作
#define CHASSIS_STICK_FULL              960.0f                                    // 摇杆单边量程，计数，>0；增大降低灵敏度

/*============================== 手动平地行驶 ==============================*/
#define CHASSIS_VX_MAX_MM_S             1600.0f                                   // 前后速度，mm/s，>0；增大提高前后满杆速度，受电机限速约束
#define CHASSIS_VY_MAX_MM_S             1500.0f                                   // 横移速度，mm/s，>0；增大提高横移满杆速度，注意侧滑
#define CHASSIS_WZ_MAX_RAD_S            2.5f                                      // 自转角速度，rad/s，>0；增大提高满杆转速
#define CHASSIS_MOTOR_MAX_RPM           5000.0f                                   // 补偿后电机目标转速上限，rpm，(0,32767]；减小会更早等比例限制四轮
#define CHASSIS_MOTOR_ACCEL_RPM_S       12000.0f                                  // 电机目标加速度，rpm/s，>0；增大起步更快，过大易打滑
#define CHASSIS_MOTOR_DECEL_RPM_S       20000.0f                                  // 电机目标减速度，rpm/s，>0；增大缩短回中减速时间，过大易冲击
#define CHASSIS_RAMP_MAX_DT_MS          5U                                        // 单次斜坡时间上限，ms，≥1；减小可限制任务延迟后的速度跳变

/*============================== 手动平移纠偏 ==============================*/
#define CHASSIS_TRIM_GAIN               0.25f                                     // 纠偏比例，无量纲，零到一，增大加强纠偏，零关闭
#define CHASSIS_TRIM_MAX_MM_S           30.0f                                     // 每轮最大修正量，毫米每秒，非负，减小可缓和修正

/*============================== 底盘参数 ==============================*/
typedef struct
{
    float wheel_dia_mm;                 // 麦轮直径，单位 mm；换轮子后同步修改，影响轮速换算
    float wheelbase_mm;                 // 前后麦轮中心距，单位 mm；影响旋转时车轮速度配比
    float track_mm;                     // 左右麦轮中心距，单位 mm；影响旋转时车轮速度配比
    BSP_CAN_Bus_e can_bus;              // 3508 所接的 CAN 总线；改总线时同时改 board_config.c
    float gear_ratio;                   // 电机减速比；3508 标配 19
    int8_t wheel_dir[4];                // 轮序 LF/RF/LB/RB 的 1/-1 方向；某个轮反了只改对应项
    uint8_t motor_id[4];                // 轮序 LF/RF/LB/RB 的 3508 电调 ID，0 表示未接
    float wheel_scale[4];               // 轮序 LF/RF/LB/RB 的速度补偿系数；1.0 不补偿，>1 提高该轮目标转速，按实测满杆转速比例标定
} chassis_config_t;

extern const chassis_config_t chassis_config;

#endif
