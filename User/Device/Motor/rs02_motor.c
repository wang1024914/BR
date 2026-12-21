#include "rs02_motor.h"
#include "Motor_config.h"
#include <math.h>

/* 灵足 RS02 使用说明书，私有协议通信类型 1、2 的满量程。 */
#define POS_MAX     12.5663706f  // ±4π rad
#define SPEED_MAX   44.0f        // ±44 rad/s
#define TORQUE_MAX  17.0f        // ±17 N·m

static const uint8_t ids[] = RS02_MOTOR_IDS;
static const BSP_CAN_Bus_e bus = RS02_CAN_BUS_INDEX;
static uint8_t ready;
static volatile RS02_Feedback_t feedback[sizeof(ids)];
static volatile uint8_t received[sizeof(ids)];

_Static_assert(sizeof(ids) == 4U, "Expected four RS02 IDs");
_Static_assert(RS02_HOST_ID < 255U && RS02_CAN_BUS_INDEX < BSP_CAN_BUS_COUNT, "Invalid RS02 config");

static size_t FindMotor(uint8_t id)
{
    for (size_t i = 0; i < sizeof(ids); i++)
    {
        if (ids[i] == id)
        {
            return i;
        }
    }
    return sizeof(ids);
}

static uint16_t ReadBE(const uint8_t *data)
{
    return ((uint16_t)data[0] << 8) | data[1];
}

static void RS02_RxCallback(BSP_CAN_Bus_e source, const BSP_CAN_Frame_t *frame)
{
    if (source != bus || frame->length != 8U || (frame->id >> 24) != 2U ||
        (uint8_t)frame->id != RS02_HOST_ID)
    {
        return;
    }

    size_t i = FindMotor((uint8_t)(frame->id >> 8));
    if (i == sizeof(ids))
    {
        return;
    }

    feedback[i] = (RS02_Feedback_t){
        .position_rad  = ReadBE(frame->data) * (2 * POS_MAX / 65535.0f) - POS_MAX,
        .speed_rad_s   = ReadBE(frame->data + 2) * (2 * SPEED_MAX / 65535.0f) - SPEED_MAX,
        .torque_nm     = ReadBE(frame->data + 4) * (2 * TORQUE_MAX / 65535.0f) - TORQUE_MAX,
        .temperature_c = ReadBE(frame->data + 6) * 0.1f,
        .fault         = (frame->id >> 16) & 0x3FU,
        .state         = (frame->id >> 22) & 3U,
        .last_rx_ms    = HAL_GetTick()
    };
    received[i] = 1U;
}

BSP_CAN_Status_e RS02_Init(void)
{
    for (size_t i = 0; i < sizeof(ids); i++)
    {
        if (ids[i] == 0U || ids[i] == 255U || ids[i] == RS02_HOST_ID || FindMotor(ids[i]) != i)
        {
            return BSP_CAN_INVALID_ARGUMENT;
        }
    }
    BSP_CAN_Status_e status = BSP_CAN_RegisterExtRxCallback(bus, RS02_RxCallback);
    ready = (status == BSP_CAN_OK);
    return status;
}

uint8_t RS02_GetFeedback(uint8_t id, RS02_Feedback_t *out)
{
    size_t i = FindMotor(id);
    if (out == NULL || i == sizeof(ids) || !received[i])
    {
        return 0U;
    }

    /* 防止复制期间 CAN 中断更新半帧。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = feedback[i];
    __set_PRIMASK(mask);
    return 1U;
}

static BSP_CAN_Status_e Send(uint8_t id, uint32_t type, uint32_t field, BSP_CAN_Frame_t frame)
{
    if (!ready || FindMotor(id) == sizeof(ids))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    frame.id = (type << 24) | (field << 8) | id;
    frame.length = 8U;
    return BSP_CAN_SendExt(bus, &frame);
}

BSP_CAN_Status_e RS02_Enable(uint8_t id)
{
    return Send(id, 3U, RS02_HOST_ID, (BSP_CAN_Frame_t){0});
}

BSP_CAN_Status_e RS02_Stop(uint8_t id)
{
    return Send(id, 4U, RS02_HOST_ID, (BSP_CAN_Frame_t){0});
}

BSP_CAN_Status_e RS02_ClearFault(uint8_t id)
{
    return Send(id, 4U, RS02_HOST_ID, (BSP_CAN_Frame_t){.data = {1U}});
}

BSP_CAN_Status_e RS02_SetMotionMode(uint8_t id)
{
    /* 类型 18 按小端写 run_mode (0x7005)，Byte4 = 0。 */
    return Send(id, 18U, RS02_HOST_ID, (BSP_CAN_Frame_t){.data = {0x05U, 0x70U}});
}

static uint16_t Encode(float value, float min, float max)
{
    if (value <= min) return 0U;
    if (value >= max) return UINT16_MAX;
    return (uint16_t)((value - min) * 65535.0f / (max - min));
}

BSP_CAN_Status_e RS02_Control(uint8_t id, float position_rad, float speed_rad_s,
                             float kp, float kd, float torque_nm)
{
    if (!isfinite(position_rad) || !isfinite(speed_rad_s) || !isfinite(kp) ||
        !isfinite(kd) || !isfinite(torque_nm))
    {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    /* 类型 1 的力矩放在扩展 ID 中，其余四项按大端排列。 */
    uint16_t words[] = {Encode(position_rad, -POS_MAX, POS_MAX),
                        Encode(speed_rad_s, -SPEED_MAX, SPEED_MAX),
                        Encode(kp, 0.0f, 500.0f), Encode(kd, 0.0f, 5.0f)};
    BSP_CAN_Frame_t frame = {0};
    for (size_t i = 0; i < 4U; i++)
    {
        frame.data[2 * i] = words[i] >> 8;
        frame.data[2 * i + 1] = (uint8_t)words[i];
    }
    return Send(id, 1U, Encode(torque_nm, -TORQUE_MAX, TORQUE_MAX), frame);
}
