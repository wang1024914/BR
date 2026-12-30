#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
t=Test/Climb
mkdir -p "$t/build"
src=${1:-User/Control/Climb}
motor=User/Device/Motor
rc=User/Device/Remote
lift=User/Control
chassis=User/Control/Chassis
for step in 0 1; do
    echo "CLIMB_STEP_CONFIRM=$step"
    gcc -DCLIMB_STEP_CONFIRM=$step -std=c11 -O2 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all \
        -I"$t/host" -I"$src" -I"$motor" -I"$rc" -I"$lift" -I"$chassis" \
        -IUser/Config -IUser/BSP -IUser/Alogorithm \
        "$src/climb.c" "$chassis/chassis_control.c" "$motor/dji_motor.c" "$lift/Chassis_lift.c" \
        "$rc/remote_revice.c" User/Config/board_config.c User/Alogorithm/pid.c \
        User/Control/Chassis/mecanum.c -x c "$t/host/scenarios.inc" -lm -o "$t/build/verify"
    "$t/build/verify" pi
    for scenario in ramp limit override trim interlock latch switches cycle stop reset offline stale crc delay boot liftfault uart drive_stop; do
        "$t/build/verify" "$scenario"
    done
    "$t/build/verify" deviation
    if [ "$step" = 1 ]; then
        "$t/build/verify" tap
        "$t/build/verify" early
    fi
    "$t/build/verify" slow_front
    "$t/build/verify" slow_rear
    "$t/build/verify" lift_jam
    "$t/build/verify" rise_entry
    "$t/build/verify" approach
    "$t/build/verify" rise_hold
    "$t/build/verify" down_confirm
    "$t/build/verify" down_hold
    "$t/build/verify" down_stop
    "$t/build/verify" down_vision
    "$t/build/verify" down_front
    "$t/build/verify" down_rear
    "$t/build/verify" down_jam
    "$t/build/verify" ascent
done
