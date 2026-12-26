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
