#ifndef CLIMB_H
#define CLIMB_H

/* L1→L2 爬升五步流程（Test/ 最小逻辑测试版）。
 * 高度单位 mm，0 = 底盘最低位（升降机构上的打印件顶住底盘铝架处）。
 * RS02 ID 与角位：1=右前(RF)，2=右后(RB)，3=左后(LB)，4=左前(LF)。
 * 前组 = 4(LF)、1(RF)；后组 = 3(LB)、2(RB)。 */

typedef enum
{
    CLIMB_IDLE = 0,        /* 待机，轮组在最低位 */
    CLIMB_FRONT_SUPPORT,   /* 前支撑：四组升到 L2 高度，前支撑杆落到 L2 顶面 */
    CLIMB_LIFT_FRONT,      /* 抬前轮：前组下降，前支撑杆撑住底盘，前轮离地 */
    CLIMB_FORWARD,         /* 前移：前进到前轮落到 L2 */
    CLIMB_REAR_SUPPORT,    /* 后支撑：继续前进到后支撑杆落到 L2 顶面 */
    CLIMB_LIFT_REAR,       /* 抬后轮：后组下降，后支撑杆撑住底盘，后轮离地 */
    CLIMB_ADVANCE_REAR,    /* 后移：前进到后轮落到 L2 */
    CLIMB_DONE             /* 完成 */
} Climb_Stage_e;

typedef struct
{
    Climb_Stage_e stage;
} Climb_t;

typedef struct
{
    float target_mm[4];    /* RS02 ID1~ID4 目标高度 */
    unsigned char drive;   /* 1 = 底盘前进，0 = 停 */
} Climb_Action_t;

float Climb_MmToRad(float mm);

void Climb_Init(Climb_t *climb);
void Climb_Start(Climb_t *climb);

/* 输入四组 RS02 当前高度与前进到位标志，输出本阶段目标；
 * 到达目标后自动切到下一阶段。drive_done 只在前进阶段使用。 */
void Climb_Update(Climb_t *climb,
                  const float height_mm[4],
                  unsigned char drive_done,
                  Climb_Action_t *action);

#endif
