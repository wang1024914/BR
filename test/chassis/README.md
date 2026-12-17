# BR 底盘测试（临时）

测试通过后，麦轮解算迁入 `User/Control/Chassis`，本目录删除。

- `mecanum.c/h`：纯麦轮逆解，不依赖 HAL，可在 PC 上编译运行。
- `mecanum_test.c`：PC 断言，参数为 BR 的轮径 127 mm、前后轮中心距 408 mm、左右轮中心距 340 mm，覆盖直行、横移、自转、斜向、叠加与 3508（19:1）rpm 换算。

```bash
gcc -std=c99 -Wall -Wextra -Werror test/chassis/mecanum.c test/chassis/mecanum_test.c -lm -o /tmp/br_mecanum_test && /tmp/br_mecanum_test
```

四个 3508 挂 FDCAN1，电调 ID 待整车接线后填写；麦轮若装成 O 型，横移 vy 符号取反。
