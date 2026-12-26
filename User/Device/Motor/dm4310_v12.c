#include "dm4310_v12.h"

#include <math.h>
#include <string.h>

#include "Motor_config.h"
#include "bsp_can.h"
#include "main.h"

#define DM4310_V12_READ_FRAME_ID       0x7FFU
#define DM4310_V12_READ_COMMAND        0x33U
#define DM4310_V12_REG_CTRL_MODE       0x0AU
#define DM4310_V12_REG_PMAX            0x15U
#define DM4310_V12_REG_VMAX            0x16U
#define DM4310_V12_REG_TMAX            0x17U
#define DM4310_V12_REG_MOTOR_POS       0x50U
#define DM4310_V12_REG_OUTPUT_POS      0x51U
#define DM4310_V12_ENABLE_TAIL         0xFCU
#define DM4310_V12_DISABLE_TAIL        0xFDU
#define DM4310_V12_PARAM_COUNT         6U

static const uint8_t s_parameter_registers[DM4310_V12_PARAM_COUNT] = {
    DM4310_V12_REG_CTRL_MODE,
    DM4310_V12_REG_PMAX,
    DM4310_V12_REG_VMAX,
    DM4310_V12_REG_TMAX,
    DM4310_V12_REG_MOTOR_POS,
    DM4310_V12_REG_OUTPUT_POS
};

static DM4310_V12_Status_t s_status;
static float s_command_position_rad;
static float s_command_velocity_rad_s;
static float s_command_kp;
static float s_command_kd;
static float s_command_torque_ff_nm;
static bool s_command_active;
static uint32_t s_control_mode;
static uint32_t s_last_rx_ms;
static uint32_t s_last_query_ms;
static uint32_t s_last_command_ms;
static uint8_t s_next_parameter_index;
static bool s_enable_sent;

static BSP_CAN_Bus_e can_bus(void)
{
    return (BSP_CAN_Bus_e)DM4310_V12_CAN_BUS_INDEX;
}

static int send_frame(uint32_t id, const uint8_t data[8])
{
    BSP_CAN_Frame_t frame = {0};

    frame.id = id;
    frame.length = 8U;
    memcpy(frame.data, data, sizeof(frame.data));

    if (BSP_CAN_Send(can_bus(), &frame) != BSP_CAN_OK)
    {
        return DM4310_V12_ERR_CAN;
    }

    return DM4310_V12_OK;
}

static int send_parameter_read(uint8_t register_id)
{
    uint8_t data[8] = {0U};

    data[0] = (uint8_t)(DM4310_V12_ESC_ID & 0xFFU);
    data[1] = (uint8_t)((DM4310_V12_ESC_ID >> 8U) & 0x07U);
    data[2] = DM4310_V12_READ_COMMAND;
    data[3] = register_id;

    return send_frame(DM4310_V12_READ_FRAME_ID, data);
}

static int send_special_command(uint8_t tail)
{
    uint8_t data[8] = {
        0xFFU, 0xFFU, 0xFFU, 0xFFU,
        0xFFU, 0xFFU, 0xFFU, tail
    };

    return send_frame(DM4310_V12_ESC_ID, data);
}

static uint16_t float_to_uint(float value, float minimum, float maximum, uint8_t bits)
{
    const uint32_t maximum_code = (1UL << bits) - 1UL;

    if (value < minimum)
    {
        value = minimum;
    }
    else if (value > maximum)
    {
        value = maximum;
    }

    return (uint16_t)(((value - minimum) / (maximum - minimum)) * (float)maximum_code);
}

static float uint_to_float(uint32_t value, float minimum, float maximum, uint8_t bits)
{
    const uint32_t maximum_code = (1UL << bits) - 1UL;

    return ((float)value / (float)maximum_code) * (maximum - minimum) + minimum;
}

static int send_mit_command(void)
{
    uint8_t data[8];
    const uint16_t p = float_to_uint(s_command_position_rad,
                                     -s_status.p_max_rad,
                                     s_status.p_max_rad,
                                     16U);
    const uint16_t v = float_to_uint(s_command_velocity_rad_s,
                                     -s_status.v_max_rad_s,
                                     s_status.v_max_rad_s,
                                     12U);
    const uint16_t kp = float_to_uint(s_command_kp, 0.0f, 500.0f, 12U);
    const uint16_t kd = float_to_uint(s_command_kd, 0.0f, 5.0f, 12U);
    const uint16_t t = float_to_uint(s_command_torque_ff_nm,
                                     -s_status.t_max_nm,
                                     s_status.t_max_nm,
                                     12U);

    data[0] = (uint8_t)(p >> 8U);
    data[1] = (uint8_t)p;
    data[2] = (uint8_t)(v >> 4U);
    data[3] = (uint8_t)(((v & 0x0FU) << 4U) | (kp >> 8U));
    data[4] = (uint8_t)kp;
    data[5] = (uint8_t)(kd >> 4U);
    data[6] = (uint8_t)(((kd & 0x0FU) << 4U) | (t >> 8U));
    data[7] = (uint8_t)t;

    return send_frame(DM4310_V12_ESC_ID, data);
}

static bool parameters_are_ready(void)
{
    return (s_control_mode == DM4310_V12_REQUIRED_MODE) &&
           (isfinite(s_status.p_max_rad) && (s_status.p_max_rad > 0.0f)) &&
           (isfinite(s_status.v_max_rad_s) && (s_status.v_max_rad_s > 0.0f)) &&
           (isfinite(s_status.t_max_nm) && (s_status.t_max_nm > 0.0f));
}

static float read_float(const uint8_t data[8])
{
    uint32_t value_bits = ((uint32_t)data[7] << 24U) |
                          ((uint32_t)data[6] << 16U) |
                          ((uint32_t)data[5] << 8U) |
                          (uint32_t)data[4];
    float value;

    memcpy(&value, &value_bits, sizeof(value));
    return value;
}

static void update_parameter_reply(const uint8_t data[8])
{
    const uint8_t register_id = data[3];
    const float value = read_float(data);

    if (register_id == DM4310_V12_REG_CTRL_MODE)
    {
        uint32_t mode = ((uint32_t)data[7] << 24U) |
                        ((uint32_t)data[6] << 16U) |
                        ((uint32_t)data[5] << 8U) |
                        (uint32_t)data[4];
        s_control_mode = mode;
    }
    else if (register_id == DM4310_V12_REG_PMAX)
    {
        if (isfinite(value) && (value > 0.0f)) { s_status.p_max_rad = value; }
    }
    else if (register_id == DM4310_V12_REG_VMAX)
    {
        if (isfinite(value) && (value > 0.0f)) { s_status.v_max_rad_s = value; }
    }
    else if (register_id == DM4310_V12_REG_TMAX)
    {
        if (isfinite(value) && (value > 0.0f)) { s_status.t_max_nm = value; }
    }
    else if (register_id == DM4310_V12_REG_MOTOR_POS)
    {
        if (isfinite(value))
        {
            s_status.motor_position_rad = value;
            s_status.position_valid = true;
        }
    }
    else if (register_id == DM4310_V12_REG_OUTPUT_POS)
    {
        if (isfinite(value))
        {
            s_status.output_position_rad = value;
            s_status.output_position_tick = HAL_GetTick();
            s_status.output_position_valid = true;
        }
    }
    s_status.parameters_ready = parameters_are_ready();
}

static void update_status_feedback(const uint8_t data[8])
{
    const uint8_t error_code = (uint8_t)(data[0] >> 4U);
    const uint32_t position = ((uint32_t)data[1] << 8U) | data[2];
    s_status.error_code = error_code;
    if (s_status.parameters_ready)
    {
        const uint32_t torque = ((uint32_t)(data[4] & 15U) << 8U) | data[5];
        s_status.torque_nm = uint_to_float(torque, -s_status.t_max_nm, s_status.t_max_nm, 12U);
        s_status.motor_position_rad = uint_to_float(position,
                                                    -s_status.p_max_rad,
                                                    s_status.p_max_rad,
                                                    16U);
        s_status.position_valid = true;
    }
}

static void DM4310_V12_RxCallback(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    if ((bus != can_bus()) || (frame == NULL) || (frame->length != 8U))
    {
        return;
    }

    if ((frame->id == DM4310_V12_MST_ID) &&
        (frame->data[0] == (uint8_t)DM4310_V12_ESC_ID) &&
        (frame->data[1] == 0U) &&
        (frame->data[2] == DM4310_V12_READ_COMMAND))
    {
        update_parameter_reply(frame->data);
        s_status.online = true;
        s_last_rx_ms = HAL_GetTick();
        return;
    }

    if ((frame->id == DM4310_V12_MST_ID) &&
        ((frame->data[0] & 0x0FU) == (uint8_t)(DM4310_V12_ESC_ID & 0x0FU)))
    {
        update_status_feedback(frame->data);
        s_status.online = true;
        s_last_rx_ms = HAL_GetTick();

        if ((s_status.error_code != 0U) && (s_status.error_code != 1U))
        {
            s_command_active = false;
            s_enable_sent = false;
        }
    }
}

void DM4310_V12_Init(void)
{
    memset(&s_status, 0, sizeof(s_status));
    s_command_position_rad = 0.0f;
    s_command_velocity_rad_s = 0.0f;
    s_command_kp = 0.0f;
    s_command_kd = 0.0f;
    s_command_torque_ff_nm = 0.0f;
    s_command_active = false;
    s_control_mode = 0U;
    s_last_rx_ms = 0U;
    s_last_query_ms = HAL_GetTick();
    s_last_command_ms = 0U;
    s_next_parameter_index = 0U;
    s_enable_sent = false;
    (void)BSP_CAN_RegisterRxCallback(can_bus(), DM4310_V12_RxCallback);
}

void DM4310_V12_Update(void)
{
    /* 与接收回调互斥，避免在判定掉线时覆盖新帧。发送留在临界区外。 */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now_ms = HAL_GetTick();
    const bool expired = s_status.online && now_ms - s_last_rx_ms > DM4310_V12_OFFLINE_TIMEOUT_MS;
    if (expired)
    {
        s_status.online = false;
        s_status.position_valid = false;
        s_status.output_position_valid = false;
        s_enable_sent = false;
    }
    __set_PRIMASK(mask);
    if (expired && s_command_active) { (void)DM4310_V12_Disable(); }

    if (s_command_active)
    {
        if (!s_status.online || !s_status.parameters_ready || s_status.error_code > 1U)
        {
            (void)DM4310_V12_Disable();
            return;
        }

        if (!s_enable_sent)
        {
            if (send_special_command(DM4310_V12_ENABLE_TAIL) == DM4310_V12_OK)
            {
                s_enable_sent = true;
                s_last_command_ms = now_ms;
            }
            return;
        }

        if ((now_ms - s_last_command_ms) >= DM4310_V12_COMMAND_PERIOD_MS)
        {
            if (send_mit_command() == DM4310_V12_OK)
            {
                s_last_command_ms = now_ms;
            }
        }
    }

    /* 控制期间也读参数，确保 0x51 绝对位置持续更新，而非刚使能就停止读取。 */
    if ((now_ms - s_last_query_ms) >= DM4310_V12_PARAMETER_POLL_MS)
    {
        uint8_t register_id = s_parameter_registers[s_next_parameter_index];

        s_last_query_ms = now_ms;
        s_next_parameter_index++;
        if (s_next_parameter_index >= DM4310_V12_PARAM_COUNT)
        {
            s_next_parameter_index = 0U;
        }

        (void)send_parameter_read(register_id);
    }
}

int DM4310_V12_GetStatus(DM4310_V12_Status_t *out)
{
    if (out == NULL)
    {
        return DM4310_V12_ERR_PARAM;
    }

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = s_status;
    __set_PRIMASK(mask);
    return DM4310_V12_OK;
}

int DM4310_V12_SetMitCommand(float position_rad,
                             float velocity_rad_s,
                             float kp,
                             float kd,
                             float torque_ff_nm)
{
    if (!isfinite(position_rad) || !isfinite(velocity_rad_s) ||
        !isfinite(kp) || !isfinite(kd) || !isfinite(torque_ff_nm))
    {
        return DM4310_V12_ERR_PARAM;
    }

    s_command_position_rad = position_rad;
    s_command_velocity_rad_s = velocity_rad_s;
    s_command_kp = kp;
    s_command_kd = kd;
    s_command_torque_ff_nm = torque_ff_nm;
    s_command_active = true;
    return DM4310_V12_OK;
}

int DM4310_V12_Disable(void)
{
    const int result = send_special_command(DM4310_V12_DISABLE_TAIL);

    s_command_active = false;
    s_enable_sent = false;
    return result;
}
