#include "board_config.h"

const chassis_config_t chassis_config =
{
    .wheel_dia_mm = 127.0f,
    .wheelbase_mm = 340.0f,
    .track_mm     = 408.0f,
    .can_bus      = BSP_CAN_BUS_2,
    .gear_ratio   = 19.0f,
    .wheel_dir    = {1, -1, 1, -1},

    .motor_id     = {4, 6, 7, 5},
    .wheel_scale  = {1.06f, 1.0f, 1.0f, 1.0f},
};
