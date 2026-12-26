#include "dm4340p.h"
#include <math.h>
#include <string.h>
#include "Lift_config.h"
#include "bsp_can.h"
#include "main.h"

static DM4340P_Status_t s_status;
static uint32_t s_mode;
static uint8_t s_parameter_mask;
static uint8_t s_query_index;
static uint32_t s_last_query_ms;
static float s_previous_raw;
/* 绝对位置优先，每 20 ms 一次；量程与模式每 100 ms 复核一次。 */
static const uint8_t s_registers[] = {0x51U,0x0AU,0x51U,0x15U,0x51U,0x16U,0x51U,0x17U};

static bool Send(uint32_t id, const uint8_t data[8])
{
    BSP_CAN_Frame_t frame = {0};
    frame.id = id;
    frame.length = 8U;
    memcpy(frame.data, data, 8U);
    return BSP_CAN_Send((BSP_CAN_Bus_e)SKY_LIFT_CAN_INDEX, &frame) == BSP_CAN_OK;
}

static void Receive(BSP_CAN_Bus_e bus, const BSP_CAN_Frame_t *frame)
{
    if (bus != (BSP_CAN_Bus_e)SKY_LIFT_CAN_INDEX || frame == NULL ||
        frame->id != SKY_LIFT_FEEDBACK_ID || frame->length != 8U)
    {
        return;
    }
    const uint8_t *d = frame->data;
    const uint32_t now = HAL_GetTick();
    if (d[0] == SKY_LIFT_ESC_ID && d[1] == 0U && d[2] == 0x33U)
    {
        uint32_t bits = (uint32_t)d[4] | ((uint32_t)d[5] << 8U) |
                        ((uint32_t)d[6] << 16U) | ((uint32_t)d[7] << 24U);
        float value;
        memcpy(&value, &bits, sizeof(value));
        if (d[3] == 0x0AU) { s_mode = bits; s_parameter_mask |= 1U; }
        else if (isfinite(value))
        {
            if (d[3] == 0x15U && value > 0.0f) { s_status.p_max_rad = value; s_parameter_mask |= 2U; }
            if (d[3] == 0x16U && value > 0.0f) { s_status.v_max_rad_s = value; s_parameter_mask |= 4U; }
            if (d[3] == 0x17U && value > 0.0f) { s_status.t_max_nm = value; s_parameter_mask |= 8U; }
            if (d[3] == 0x51U)
            {
                if (!s_status.position_valid) { s_status.position_rad = value; }
                else
                {
                    float delta = value - s_previous_raw;
                    if (delta > 3.14159265f) { delta -= 6.28318531f; }
                    if (delta < -3.14159265f) { delta += 6.28318531f; }
                    s_status.position_rad += delta;
                }
                s_previous_raw = value;
                s_status.position_valid = true;
                s_status.last_position_ms = now;
            }
        }
        s_status.parameters_ready = s_parameter_mask == 15U && s_mode == 1U &&
                                    s_status.t_max_nm >= SKY_LIFT_TORQUE_LIMIT_NM;
        return;
    }
    if ((d[0] & 15U) != SKY_LIFT_ESC_ID || !s_status.parameters_ready) { return; }
    uint32_t velocity = ((uint32_t)d[3] << 4U) | (d[4] >> 4U);
    uint32_t torque = ((uint32_t)(d[4] & 15U) << 8U) | d[5];
    s_status.error = d[0] >> 4U;
    s_status.velocity_rad_s = ((float)velocity / 4095.0f * 2.0f - 1.0f) * s_status.v_max_rad_s;
    s_status.torque_nm = ((float)torque / 4095.0f * 2.0f - 1.0f) * s_status.t_max_nm;
    s_status.last_feedback_ms = now;
    s_status.feedback_valid = true;
}

bool DM4340P_Init(void)
{
    memset(&s_status, 0, sizeof(s_status));
    s_mode = 0U;
    s_parameter_mask = 0U;
    s_query_index = 0U;
    s_last_query_ms = HAL_GetTick();
    s_previous_raw = 0.0f;
    return BSP_CAN_RegisterRxCallback((BSP_CAN_Bus_e)SKY_LIFT_CAN_INDEX, Receive) == BSP_CAN_OK;
}

void DM4340P_Update(void)
{
    uint32_t now = HAL_GetTick();
    if (now - s_last_query_ms < SKY_LIFT_PERIOD_MS) { return; }
    s_last_query_ms = now;
    uint8_t data[8] = {SKY_LIFT_ESC_ID & 0xFFU, SKY_LIFT_ESC_ID >> 8U,
                      0x33U, s_registers[s_query_index], 0U,0U,0U,0U};
    if (Send(0x7FFU, data)) { s_query_index = (s_query_index + 1U) % sizeof(s_registers); }
}

void DM4340P_GetStatus(DM4340P_Status_t *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = s_status;
    __set_PRIMASK(mask);
}

bool DM4340P_Enable(void)
{
    const uint8_t data[8] = {255U,255U,255U,255U,255U,255U,255U,0xFCU};
    return Send(SKY_LIFT_ESC_ID, data);
}

bool DM4340P_SendTorque(float torque_nm)
{
    DM4340P_Status_t state;
    DM4340P_GetStatus(&state);
    if (!state.parameters_ready || !isfinite(torque_nm)) { return false; }
    if (torque_nm > SKY_LIFT_TORQUE_LIMIT_NM) { torque_nm = SKY_LIFT_TORQUE_LIMIT_NM; }
    if (torque_nm < -SKY_LIFT_TORQUE_LIMIT_NM) { torque_nm = -SKY_LIFT_TORQUE_LIMIT_NM; }
    float scale = 4095.0f / (2.0f * state.t_max_nm);
    uint16_t t = (uint16_t)((torque_nm + state.t_max_nm) * scale + 0.5f);
    /* 量化后的力矩也向限幅区间内收敛，避免负向截断多输出一个码。 */
    float minimum = (state.t_max_nm - SKY_LIFT_TORQUE_LIMIT_NM) * scale;
    uint16_t min_code = (uint16_t)minimum;
    if ((float)min_code < minimum) { min_code++; }
    uint16_t max_code = (uint16_t)((state.t_max_nm + SKY_LIFT_TORQUE_LIMIT_NM) * scale);
    if (t < min_code) { t = min_code; }
    if (t > max_code) { t = max_code; }
    /* MIT 内部 KP=KD=0，仅外部位置/速度环计算并限幅的总力矩。 */
    uint8_t data[8] = {0x7FU,0xFFU,0x7FU,0xF0U,0U,0U,(uint8_t)(t >> 8U),(uint8_t)t};
    return Send(SKY_LIFT_ESC_ID, data);
}
