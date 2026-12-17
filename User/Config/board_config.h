#ifndef _BOARD_CONFIG_H
#define _BOARD_CONFIG_H

#include <stdint.h>
#include "bsp_can.h"

typedef struct
{
    float wheel_dia_mm;                 // 麦轮外径
    float wheelbase_mm;                 // 前后轮中心距
    float track_mm;                     // 左右轮中心距
    BSP_CAN_Bus_e can_bus;              // 四个底盘电机所在总线
    float gear_ratio;                   // 3508 减速比，标配 19:1
    int8_t wheel_dir[4];                // 顺序为 LF、RF、LB、RB，电机装反时置 -1
    uint8_t motor_id[4];                // 顺序为 LF、RF、LB、RB，0 表示待定
} chassis_config_t;

extern const chassis_config_t chassis_config;

#endif
