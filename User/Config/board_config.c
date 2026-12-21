#include "board_config.h"

const chassis_config_t chassis_config =
{
    .wheel_dia_mm = 127.0f,
    .wheelbase_mm = 340.0f,
    .track_mm     = 408.0f,
    .can_bus      = BSP_CAN_BUS_1,
    .gear_ratio   = 19.0f,
    .wheel_dir    = {1, 1, 1, 1},

    // 四个 3508 的电调 ID 待整车接线后填写
    .motor_id     = {0, 0, 0, 0},
};
