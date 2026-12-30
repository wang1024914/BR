#ifndef CLIMB_H
#define CLIMB_H

/* L1↔L2 升降流程（Test/ 最小逻辑测试版）。
 * 高度单位 mm，0 = 底盘最低位（升降机构上的打印件顶住底盘铝架处）。
 * RS02 ID 与角位：1=右前(RF)，2=右后(RB)，3=左后(LB)，4=左前(LF)。
 * 前组 = 4(LF)、1(RF)；后组 = 3(LB)、2(RB)。
 * 上升顺序：前支撑 → 前支撑杆上 L2 → 前支撑落面 → 抬前轮 → 前移 → 抬后轮 → 后支撑 → 后移。
 * 下降顺序：上升的逆序，倒车从 L2 退回 L1。 */

typedef enum
{
    CLIMB_IDLE = 0,
    /* 上升 L1→L2 */
    CLIMB_FRONT_SUPPORT,   /* 前支撑：四组升到 L2 高度，前支撑杆落到 L2 顶面 */
    CLIMB_FRONT_ON,        /* 前支撑杆上 L2：前进让前支撑杆越过 L2 边 */
    CLIMB_FRONT_LOWER,     /* 前支撑落面：降回 283，支撑杆落在 L2 顶面撑住 */
    CLIMB_LIFT_FRONT,      /* 抬前轮：前组轮组收回（前轮升起离地），前支撑杆撑住底盘 */
    CLIMB_FORWARD,         /* 前移：前进到前轮落到 L2 */
    CLIMB_LIFT_REAR,       /* 抬后轮：后组轮组收回（后轮升起离地），后支撑杆撑住底盘 */
    CLIMB_REAR_SUPPORT,    /* 后支撑：继续前进到后支撑杆落到 L2 顶面 */
    CLIMB_ADVANCE_REAR,    /* 后移：前进到后轮落到 L2 */
    CLIMB_DONE,            /* 上升完成 */
    /* 下降 L2→L1（上升的逆序） */
    CLIMB_DOWN_EDGE,       /* 倒车到后轮出 L2 边 */
    CLIMB_DOWN_REAR_DRIVE, /* 倒车，后轮落到 L1 */
    CLIMB_DOWN_REAR_LOWER, /* 后组下降，后轮下到 L1 高度 */
    CLIMB_DOWN_FRONT_DRIVE,/* 倒车到前轮出 L2 边 */
    CLIMB_DOWN_FRONT_LOWER,/* 前组下降，前轮下到 L1 高度 */
    CLIMB_DOWN_FRONT_OFF,  /* 前支撑杆退下 L2：倒车让前支撑杆离开 L2 边 */
    CLIMB_DOWN_LOWER,      /* 四组回最低位，底盘落到 L1 */
    CLIMB_DOWN_DONE        /* 下降完成 */
} Climb_Stage_e;

typedef struct
{
    Climb_Stage_e stage;
} Climb_t;

typedef struct
{
    float target_mm[4];    /* RS02 ID1~ID4 目标高度 */
    signed char drive;     /* 1=前进，-1=后退，0=停 */
} Climb_Action_t;

float Climb_MmToRad(float mm);

void Climb_Init(Climb_t *climb);
void Climb_Start(Climb_t *climb);      /* 开始上 L2 */
void Climb_StartDown(Climb_t *climb);  /* 开始下 L2 */

/* 输入四组 RS02 当前高度与行驶到位标志，输出本阶段目标；
 * 到达目标后自动切到下一阶段。drive_done 只在行驶阶段使用。 */
void Climb_Update(Climb_t *climb,
                  const float height_mm[4],
                  unsigned char drive_done,
                  Climb_Action_t *action);

#endif
