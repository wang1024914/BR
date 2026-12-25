#include <stdio.h>
#include <math.h>
#include "climb.h"

static int fail_count;

static void expect(int ok, const char *name)
{
    if (!ok)
    {
        printf("FAIL %s\n", name);
        fail_count++;
    }
}

static const char *Stage_Name(Climb_Stage_e stage)
{
    switch (stage)
    {
        case CLIMB_IDLE:          return "IDLE";
        case CLIMB_FRONT_SUPPORT: return "FRONT_SUPPORT";
        case CLIMB_LIFT_FRONT:    return "LIFT_FRONT";
        case CLIMB_FORWARD:       return "FORWARD";
        case CLIMB_REAR_SUPPORT:  return "REAR_SUPPORT";
        case CLIMB_LIFT_REAR:     return "LIFT_REAR";
        case CLIMB_ADVANCE_REAR:  return "ADVANCE_REAR";
        case CLIMB_DONE:          return "DONE";
    }
    return "?";
}

static void Expect_Targets(const float target_mm[4], float front_mm, float rear_mm)
{
    expect(fabsf(target_mm[0] - front_mm) < 0.01f, "ID1 右前目标高度");
    expect(fabsf(target_mm[1] - rear_mm) < 0.01f, "ID2 右后目标高度");
    expect(fabsf(target_mm[2] - rear_mm) < 0.01f, "ID3 左后目标高度");
    expect(fabsf(target_mm[3] - front_mm) < 0.01f, "ID4 左前目标高度");
}

static void Approach(float height_mm[4], const float target_mm[4], float step_mm)
{
    int i;
    float diff;

    for (i = 0; i < 4; i++)
    {
        diff = target_mm[i] - height_mm[i];
        if (diff > step_mm)
            diff = step_mm;
        if (diff < -step_mm)
            diff = -step_mm;
        height_mm[i] += diff;
    }
}

int main(void)
{
    const Climb_Stage_e expected[] = {
        CLIMB_FRONT_SUPPORT, CLIMB_LIFT_FRONT, CLIMB_FORWARD,
        CLIMB_REAR_SUPPORT, CLIMB_LIFT_REAR, CLIMB_ADVANCE_REAR, CLIMB_DONE
    };
    Climb_t climb;
    Climb_Action_t action;
    float height_mm[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    Climb_Stage_e order[16];
    Climb_Stage_e prev = CLIMB_IDLE;
    int order_count = 0;
    int drive_ticks = 0;
    int ticks = 0;
    int i;

    /* 高度换算 */
    expect(fabsf(Climb_MmToRad(172.8f) - 6.283185f) < 0.001f, "172.8 mm 一圈 = 2pi rad");
    expect(fabsf(Climb_MmToRad(300.0f) - 10.909091f) < 0.001f, "300 mm = 10.909 rad");

    Climb_Init(&climb);
    expect(climb.stage == CLIMB_IDLE, "上电待机");

    Climb_Start(&climb);
    expect(climb.stage == CLIMB_FRONT_SUPPORT, "启动进入前支撑");

    while (climb.stage != CLIMB_DONE && ticks < 1000)
    {
        Climb_Stage_e stage = climb.stage;
        unsigned char drive_done = 0;

        if (stage != prev)
        {
            order[order_count++] = stage;
            prev = stage;
            drive_ticks = 0;
        }

        if (stage == CLIMB_FORWARD || stage == CLIMB_REAR_SUPPORT || stage == CLIMB_ADVANCE_REAR)
        {
            drive_ticks++;
            if (drive_ticks >= 5)
                drive_done = 1;
        }

        Climb_Update(&climb, height_mm, drive_done, &action);

        switch (stage)
        {
            case CLIMB_FRONT_SUPPORT:
                Expect_Targets(action.target_mm, 300.0f, 300.0f);
                expect(action.drive == 0, "前支撑不动");
                break;
            case CLIMB_LIFT_FRONT:
                Expect_Targets(action.target_mm, 0.0f, 300.0f);
                expect(action.drive == 0, "抬前轮不动");
                break;
            case CLIMB_FORWARD:
                Expect_Targets(action.target_mm, 0.0f, 300.0f);
                expect(action.drive == 1, "前移前进");
                break;
            case CLIMB_REAR_SUPPORT:
                Expect_Targets(action.target_mm, 0.0f, 300.0f);
                expect(action.drive == 1, "后支撑前进");
                break;
            case CLIMB_LIFT_REAR:
                Expect_Targets(action.target_mm, 0.0f, 0.0f);
                expect(action.drive == 0, "抬后轮不动");
                break;
            case CLIMB_ADVANCE_REAR:
                Expect_Targets(action.target_mm, 0.0f, 0.0f);
                expect(action.drive == 1, "后移前进");
                break;
            default:
                break;
        }

        Approach(height_mm, action.target_mm, 40.0f);
        ticks++;
    }

    if (climb.stage == CLIMB_DONE && order_count > 0 && order[order_count - 1] != CLIMB_DONE)
        order[order_count++] = CLIMB_DONE;

    expect(climb.stage == CLIMB_DONE, "流程走完");
    expect(ticks < 1000, "没有死循环");
    expect(order_count == (int)(sizeof(expected) / sizeof(expected[0])), "阶段数量");

    for (i = 0; i < (int)(sizeof(expected) / sizeof(expected[0])) && i < order_count; i++)
    {
        if (order[i] != expected[i])
        {
            printf("FAIL 阶段顺序 [%d] 期望 %s 实际 %s\n",
                   i, Stage_Name(expected[i]), Stage_Name(order[i]));
            fail_count++;
        }
    }

    if (fail_count == 0)
        printf("Climb test PASS\n");
    else
        printf("Climb test FAIL (%d)\n", fail_count);

    return fail_count == 0 ? 0 : 1;
}
