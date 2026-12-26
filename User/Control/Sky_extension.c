#include "Sky_extension.h"
#include <math.h>
#include "Gripper_config.h"
#include "Motor_config.h"

typedef struct
{
    Sky_Extension_State_t state;
    uint32_t start_ms, last_rx, window_ms, samples;
    float start_mm, window_position_mm, sum_a;
} Extension;

static Extension s_extension;

void Sky_Extension_Init(void)
{
    (void)M2006_SetEnabled(M3508_EXTENSION_ID, false);
    s_extension = (Extension){0};
}

/* 用低速、位移和平均电流检测前伸受阻。 */
static bool Contact(const M2006_State_t *m)
{
    Extension *p = &s_extension;
    if (fabsf(m->speed_rad_s) > SKY_EXTENSION_STALL_SPEED_RAD_S) { p->samples = 0U; return false; }
    if (!p->samples || fabsf(m->position_mm - p->window_position_mm) > SKY_EXTENSION_STALL_DELTA_MM)
    {
        p->window_position_mm = m->position_mm;
        p->window_ms = m->last_rx_ms;
        p->samples = 0U;
        p->sum_a = 0.0f;
    }
    p->sum_a += m->current_a;
    p->samples++;
    if (m->last_rx_ms - p->window_ms < SKY_EXTENSION_STALL_MS) { return false; }
    const bool loaded = p->sum_a >= SKY_EXTENSION_STALL_CURRENT_A * p->samples;
    p->samples = 0U;
    return loaded;
}

static Sky_Extension_State_t Stop(void)
{
    (void)M2006_SetEnabled(M3508_EXTENSION_ID, false);
    return s_extension.state = SKY_EXT_STOPPED;
}

Sky_Extension_State_t Sky_Extension_Update(bool cancel)
{
    Extension *p = &s_extension;
    M2006_State_t m;
    if (p->state == SKY_EXT_STOPPED) { return p->state; }
    if (cancel && p->state <= SKY_EXT_SEEKING) { return Stop(); }
    if (M2006_GetState(M3508_EXTENSION_ID, &m) != M2006_OK) { return Stop(); }
    if (!m.has_feedback) { return SKY_EXT_WAITING; }
    if (!m.online) { return Stop(); }
    if (p->last_rx == m.rx_count) { return p->state; }
    p->last_rx = m.rx_count;

    switch (p->state)
    {
    case SKY_EXT_WAITING:
        p->start_ms = m.last_rx_ms;
        p->start_mm = m.position_mm;
        if (M2006_SetEnabled(M3508_EXTENSION_ID, true) != M2006_OK ||
            M2006_SetSpeedRadS(M3508_EXTENSION_ID, SKY_EXTENSION_SEEK_SPEED_RAD_S) != M2006_OK) { return Stop(); }
        p->state = SKY_EXT_SEEKING;
        break;
    case SKY_EXT_SEEKING:
    {
        const float mm = m.position_mm - p->start_mm;
        if (mm >= SKY_EXTENSION_MAX_MM || m.last_rx_ms - p->start_ms >= SKY_EXTENSION_TIMEOUT_MS) { return Stop(); }
        /* 先确认齿条确实前伸，再用受阻判定前端。 */
        if (Contact(&m))
        {
            if (mm < SKY_EXTENSION_MIN_FORWARD_MM) { return Stop(); }
            if (M2006_SetZero(M3508_EXTENSION_ID) != M2006_OK ||
                M2006_SetLinearMm(M3508_EXTENSION_ID, -SKY_EXTENSION_RETRACT_MM) != M2006_OK) { return Stop(); }
            p->start_ms = m.last_rx_ms;
            p->state = SKY_EXT_RETRACTING;
            break;
        }
        break;
    }
    case SKY_EXT_RETRACTING:
        if (m.last_rx_ms - p->start_ms >= SKY_EXTENSION_TIMEOUT_MS) { return Stop(); }
        if (fabsf(m.position_mm + SKY_EXTENSION_RETRACT_MM) <= SKY_EXTENSION_TOL_MM &&
            fabsf(m.speed_rad_s) <= SKY_EXTENSION_STALL_SPEED_RAD_S) { p->state = SKY_EXT_HOLDING; }
        break;
    default:
        break;
    }
    return p->state;
}
