#include <stdio.h>
#include <math.h>
#include "mecanum.h"

static int failures;

static void Check(const char *name, const float got[4], const float want[4])
{
    int i;
    int ok = 1;

    for (i = 0; i < 4; i++)
    {
        if (fabsf(got[i] - want[i]) > 0.05f)
        {
            ok = 0;
        }
    }

    printf("%-16s LF %8.2f  RF %8.2f  LB %8.2f  RB %8.2f  %s\n",
           name, got[0], got[1], got[2], got[3], ok ? "PASS" : "FAIL");

    if (!ok)
    {
        failures++;
    }
}

int main(void)
{
    float wheel[4];

    // 正前
    Mecanum_Solve(1000.0f, 0.0f, 0.0f, 408.0f, 340.0f, wheel);
    {
        const float want[4] = {1000.0f, 1000.0f, 1000.0f, 1000.0f};
        Check("forward", wheel, want);
    }

    // 正后
    Mecanum_Solve(-800.0f, 0.0f, 0.0f, 408.0f, 340.0f, wheel);
    {
        const float want[4] = {-800.0f, -800.0f, -800.0f, -800.0f};
        Check("backward", wheel, want);
    }

    // 左移：左侧两轮反转，右侧两轮正转
    Mecanum_Solve(0.0f, 1000.0f, 0.0f, 408.0f, 340.0f, wheel);
    {
        const float want[4] = {-1000.0f, 1000.0f, 1000.0f, -1000.0f};
        Check("strafe_left", wheel, want);
    }

    // 右移
    Mecanum_Solve(0.0f, -1000.0f, 0.0f, 408.0f, 340.0f, wheel);
    {
        const float want[4] = {1000.0f, -1000.0f, -1000.0f, 1000.0f};
        Check("strafe_right", wheel, want);
    }

    // 逆时针自转：左侧两轮反转，右侧两轮正转，速度 = wz * k，k = (408 + 340) / 2
    Mecanum_Solve(0.0f, 0.0f, 1.0f, 408.0f, 340.0f, wheel);
    {
        const float want[4] = {-374.0f, 374.0f, -374.0f, 374.0f};
        Check("rotate_ccw", wheel, want);
    }

    // 斜向 45 度：只有右前、左后两轮出力
    Mecanum_Solve(500.0f, 500.0f, 0.0f, 408.0f, 340.0f, wheel);
    {
        const float want[4] = {0.0f, 1000.0f, 1000.0f, 0.0f};
        Check("diagonal", wheel, want);
    }

    // 前进 + 左移 + 自转叠加
    Mecanum_Solve(1200.0f, 600.0f, 0.5f, 408.0f, 340.0f, wheel);
    {
        const float want[4] = {413.0f, 1987.0f, 1613.0f, 787.0f};
        Check("combined", wheel, want);
    }

    // 轮速到电机转子 rpm：×60×19/(π×127)
    {
        float rpm = 1000.0f * 60.0f * 19.0f / (3.1415926f * 127.0f);
        float want = 2857.27f;

        printf("%-16s 1000 mm/s -> %8.2f rpm  %s\n",
               "rpm_convert", rpm, fabsf(rpm - want) < 0.5f ? "PASS" : "FAIL");

        if (fabsf(rpm - want) >= 0.5f)
        {
            failures++;
        }
    }

    printf("\n%s, %d case(s) failed\n", failures ? "RESULT FAIL" : "RESULT PASS", failures);

    return failures ? 1 : 0;
}
