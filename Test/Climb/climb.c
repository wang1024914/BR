#include "climb.h"

/* 爬升参数：L2 顶面比 L1 高 300 mm；底盘最低位为 0（打印件顶住铝架），
 * 支撑杆落面时底盘升高量按支撑杆离地间隙修正，现场实测后改这里。 */
#define CLIMB_SUPPORT_MM    314.0f   /* 爬台阶时底盘升到最高行程：= LIFT_TRAVEL_MM 314 */
#define CLIMB_CLEAR_MM      0.0f     /* 前支撑越 L2 边的抬高余量：支撑高度已取最大行程 */
#define CLIMB_WHEEL_MM      0.0f     /* 抬轮后该组 RS02 回到最低位，轮底到 L2 顶面 */
#define CLIMB_TOLERANCE_MM  3.0f     /* 位置到达判定公差，别小于 RS02 闭环抖动 */

/* 22T M2.5 抬升齿轮分度圆 55 mm，一圈 2π×27.5 = 172.8 mm */
#define CLIMB_MM_PER_RAD    27.5f

static const unsigned char front_ids[2] = {4, 1};  /* 左前、右前 */
static const unsigned char rear_ids[2] = {3, 2};   /* 左后、右后 */

static void Climb_SetTarget(float target_mm[4], float front_mm, float rear_mm)
{
    target_mm[front_ids[0] - 1] = front_mm;
    target_mm[front_ids[1] - 1] = front_mm;
    target_mm[rear_ids[0] - 1] = rear_mm;
    target_mm[rear_ids[1] - 1] = rear_mm;
}

static unsigned char Climb_Reached(const float height_mm[4],
                                   const unsigned char ids[2],
                                   float target_mm)
{
    float diff0 = height_mm[ids[0] - 1] - target_mm;
    float diff1 = height_mm[ids[1] - 1] - target_mm;

    if (diff0 > CLIMB_TOLERANCE_MM || diff0 < -CLIMB_TOLERANCE_MM)
        return 0;
    if (diff1 > CLIMB_TOLERANCE_MM || diff1 < -CLIMB_TOLERANCE_MM)
        return 0;

    return 1;
}

float Climb_MmToRad(float mm)
{
    return mm / CLIMB_MM_PER_RAD;
}

void Climb_Init(Climb_t *climb)
{
    climb->stage = CLIMB_IDLE;
}

void Climb_Start(Climb_t *climb)
{
    climb->stage = CLIMB_FRONT_SUPPORT;
}

void Climb_StartDown(Climb_t *climb)
{
    climb->stage = CLIMB_DOWN_EDGE;
}

void Climb_Update(Climb_t *climb,
                  const float height_mm[4],
                  unsigned char drive_done,
                  Climb_Action_t *action)
{
    action->drive = 0;

    switch (climb->stage)
    {
        case CLIMB_FRONT_SUPPORT:
            Climb_SetTarget(action->target_mm, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM);
            if (Climb_Reached(height_mm, front_ids, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM) &&
                Climb_Reached(height_mm, rear_ids, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM))
                climb->stage = CLIMB_FRONT_ON;
            break;

        case CLIMB_FRONT_ON:
            Climb_SetTarget(action->target_mm, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM, CLIMB_SUPPORT_MM + CLIMB_CLEAR_MM);
            action->drive = 1;
            if (drive_done)
                climb->stage = CLIMB_FRONT_LOWER;
            break;

        case CLIMB_FRONT_LOWER:
            Climb_SetTarget(action->target_mm, CLIMB_SUPPORT_MM, CLIMB_SUPPORT_MM);
            if (Climb_Reached(height_mm, front_ids, CLIMB_SUPPORT_MM) &&
                Climb_Reached(height_mm, rear_ids, CLIMB_SUPPORT_MM))
                climb->stage = CLIMB_LIFT_FRONT;
            break;

        case CLIMB_LIFT_FRONT:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_SUPPORT_MM);
            if (Climb_Reached(height_mm, front_ids, CLIMB_WHEEL_MM))
                climb->stage = CLIMB_FORWARD;
            break;

        case CLIMB_FORWARD:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_SUPPORT_MM);
            action->drive = 1;
            if (drive_done)
                climb->stage = CLIMB_LIFT_REAR;
            break;

        case CLIMB_LIFT_REAR:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_WHEEL_MM);
            action->drive = 1;
            if (Climb_Reached(height_mm, rear_ids, CLIMB_WHEEL_MM))
                climb->stage = CLIMB_REAR_SUPPORT;
            break;

        case CLIMB_REAR_SUPPORT:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_WHEEL_MM);
            action->drive = 1;
            if (drive_done)
                climb->stage = CLIMB_ADVANCE_REAR;
            break;

        case CLIMB_ADVANCE_REAR:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_WHEEL_MM);
            action->drive = 1;
            if (drive_done)
                climb->stage = CLIMB_DONE;
            break;

        case CLIMB_DOWN_EDGE:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_WHEEL_MM);
            action->drive = -1;
            if (drive_done)
                climb->stage = CLIMB_DOWN_REAR_DRIVE;
            break;

        case CLIMB_DOWN_REAR_DRIVE:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_WHEEL_MM);
            action->drive = -1;
            if (drive_done)
                climb->stage = CLIMB_DOWN_REAR_LOWER;
            break;

        case CLIMB_DOWN_REAR_LOWER:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_SUPPORT_MM);
            action->drive = -1;
            if (Climb_Reached(height_mm, rear_ids, CLIMB_SUPPORT_MM))
                climb->stage = CLIMB_DOWN_FRONT_DRIVE;
            break;

        case CLIMB_DOWN_FRONT_DRIVE:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_SUPPORT_MM);
            action->drive = -1;
            if (drive_done)
                climb->stage = CLIMB_DOWN_FRONT_LOWER;
            break;

        case CLIMB_DOWN_FRONT_LOWER:
            Climb_SetTarget(action->target_mm, CLIMB_SUPPORT_MM, CLIMB_SUPPORT_MM);
            if (Climb_Reached(height_mm, front_ids, CLIMB_SUPPORT_MM))
                climb->stage = CLIMB_DOWN_FRONT_OFF;
            break;

        case CLIMB_DOWN_FRONT_OFF:
            Climb_SetTarget(action->target_mm, CLIMB_SUPPORT_MM, CLIMB_SUPPORT_MM);
            action->drive = -1;
            if (drive_done)
                climb->stage = CLIMB_DOWN_LOWER;
            break;

        case CLIMB_DOWN_LOWER:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_WHEEL_MM);
            if (Climb_Reached(height_mm, front_ids, CLIMB_WHEEL_MM) &&
                Climb_Reached(height_mm, rear_ids, CLIMB_WHEEL_MM))
                climb->stage = CLIMB_DOWN_DONE;
            break;

        case CLIMB_DONE:
        case CLIMB_DOWN_DONE:
        case CLIMB_IDLE:
        default:
            Climb_SetTarget(action->target_mm, CLIMB_WHEEL_MM, CLIMB_WHEEL_MM);
            break;
    }
}
