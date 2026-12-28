# BR 固件

RoboCon BR 主控固件，STM32H723VGTx + FreeRTOS，STM32CubeMX 生成底层 + CMake 构建。
工程骨架与 [2027Robocon/R1](../2027Robocon/R1) 保持一致，两边代码可以互相搬迁。

## 天空夹爪

**上电后收到 CAN2 ID3 反馈即可自动前伸寻端，无需按遥控器。** PC13、PC14 均为低电平，电机独立供电。首次升降前底盘四角须在机械最低位。麦轮在遥控在线且四轮反馈齐全后即可响应摇杆，方块任务期间也能行走，上电前请将摇杆回中。

[遥控器操作](Doc/BR%20遥控器控制手册.md) · [CAN2 行走接口](Doc/BR%20工程说明.md#can2-行走接口)

## 构建

在 `BR` 目录运行以下命令。PATH 需要包含 CMake 3.22+、Ninja 和 ARM GCC 工具链
（`arm-none-eabi-gcc`，本机为 STM32CubeCLT 1.22.0）。

```bash
cmake --preset Debug
cmake --build --preset Debug
```

产物为 `build/Debug/BR.elf`。使用 `Release` 预设时产物为 `build/Release/BR.elf`。

## 裸机 / RTOS 两种形态

默认构建即 RTOS 形态：`main()` 在初始化完外设后调用 `freertos_start()` 启动调度器。

需要单步调试 HAL 初始化、或临时排除 RTOS 干扰时，可以关掉 FreeRTOS：

```bash
cmake --preset Debug -B build/Debug-NoRTOS -DBR_START_FREERTOS=OFF
cmake --build build/Debug-NoRTOS
```

此时不编译内核、不链接 FreeRTOS，`main()` 停在 `while (1)`，SysTick 与
Cortex-M 异常交由 `Core/Src/stm32h7xx_it.c` 的默认实现处理。

## 使用 PowerDebugger 烧录

本工程实测使用创芯工坊 **PowerDebugger Wireless TX**，通过 CMSIS-DAP v2、SWD
和 OpenOCD 烧录 STM32H723。接好并配对无线接收端，给目标板供电，确认 SWDIO、
SWCLK、GND 和目标电压参考线连接正确。烧录会覆盖目标板中相应的 Flash 内容。

在本工程目录下编译：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

测试工程如果是复制出来的，原 `build/Debug` 缓存可能仍指向 BR 主工程；应使用
新的构建目录，不要直接使用复制来的 ELF。以下烧录路径对应上面的构建命令：

```bash
openocd -f interface/cmsis-dap.cfg \
        -c "transport select swd" \
        -f target/stm32h7x.cfg \
        -c "adapter speed 1000" \
        -c "program build/Debug/BR.elf verify reset exit"
```

输出 `Programming Finished`、`Verified OK` 和 `Resetting Target` 表示写入、
校验及复位完成；功能仍需上板验证。VS Code 的 `DAPLink: Flash` 任务使用
`build/Debug/BR.elf`，运行前确认该路径是当前工程实际构建的固件。

### Linux 连接排查

- `lsusb` 可查看设备；本次无线发射端显示 `303a:40ff ICWorkshop PowerDebugger Wireless TX`。
- 若 OpenOCD 报找不到 CMSIS-DAP，可用 `openocd -d3 ...` 查看是否有该设备的
  `Access denied`。可先用 `lsusb` 查总线和设备号，例如 Bus 003、Device 002，
  再在终端执行 `sudo setfacl -m u:$USER:rw /dev/bus/usb/003/002`；路径按实际
  编号替换。该临时权限可能在重新插拔后失效，长期使用可配置对应的 udev 规则。
- 如果已识别 CMSIS-DAP，但报 `cannot read IDR`，先检查目标板供电、无线配对和
  SWD 接线；必要时降低 `adapter speed` 重试。

## 自测工程（`Test/`）

硬件还没接齐时，先在这里单独验证。每个子目录是独立固件（自带 `main()`），
默认不参与主固件构建：

```bash
cmake -S . -B build/Debug-Test -DBR_BUILD_TESTS=ON \
      -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build/Debug-Test --target br_fdcan_bringup
```

| 目标 | 内容 | 产物 |
|---|---|---|
| `br_fdcan_bringup` | FDCAN1 内部回环自测，无需收发器/总线 | `build/Debug-Test/Test/FdcanBringup/br_fdcan_bringup.elf` |

烧进去后用 USART1（115200）看输出：`rx` 跟着 `tx` 涨且 `mismatch=0` 即为通过。

## 目录结构

```
BR/
├── Core/                 CubeMX 生成：时钟、MPU、外设初始化、中断、HAL 时基
│   ├── Inc/              main.h、gpio.h、fdcan.h、usart.h …
│   └── Src/              main.c、gpio.c、fdcan.c、usart.c、stm32h7xx_it.c …
├── Drivers/              ST HAL + CMSIS（不要手改）
├── Middlewares/
│   └── FreeRTOS-Kernel/  FreeRTOS-LTS 内核源码（不要手改）
├── FreeRTOS/
│   └── CMakeLists.txt    把内核编译成 freertos_kernel 静态库
├── User/                 所有业务代码都在这里
│   ├── Application/      FreeRTOS 任务建立与调度入口
│   ├── Config/           board_config.h、Motor_config.h、FreeRTOSConfig.h
│   ├── Alogorithm/       算法（PID）
│   ├── BSP/              板级支持层（CAN 总线封装）
│   ├── Control/          上层控制逻辑
│   └── Device/           设备驱动（电机、IMU、遥控…）
├── Doc/                  代码风格与硬件说明
├── Test/                 独立自测固件（-DBR_BUILD_TESTS=ON 才编译）
│   └── FdcanBringup/     FDCAN1 内部回环自测
└── cmake/                工具链与 CubeMX 生成的构建脚本
```

**分层规则**：`User/Control` 只写控制逻辑，参数一律放 `User/Config`；
`User/Device` 只管收发，不做控制决策。详细约定见 [Doc/code-style.md](Doc/code-style.md)。

## 常见改动入口

| 想改什么 | 改哪里 |
|---|---|
| 串口波特率、CAN 位时序、引脚 | `BR.ioc`，用 STM32CubeMX 重新生成 |
| 调试串口、心跳周期 | `User/Config/board_config.h` |
| M2006 总线/ID/方向/限幅/PID | `User/Config/Motor_config.h` |
| 任务栈/优先级/周期 | `User/Application/freertos_start.c` 顶部宏 |
| 内核堆大小、Tick 频率、中断优先级上限 | `User/Config/FreeRTOSConfig.h` |
| 新增源文件/包含路径 | `User/CMakeLists.txt` |

## 注意事项

- `Core/` 下除 `USER CODE` 段以外的内容由 CubeMX 覆盖，不要把业务代码写进去。
- `.ioc` 已设置 `CoupleFile=true`（每个外设一对 `.c/.h`）。改动外设后重新生成前，
  确认 `ProjectManager → Code Generator → Generate peripheral initialization as a pair
  of .c/.h files per peripheral` 仍处于勾选状态，否则会退回单 `main.c` 布局。
- `printf` 目前不可用：`Core/Src/syscalls.c` 的 `_write()` 依赖 `__io_putchar()`，
  后者没有实现，一旦调用 printf 会跳到 0 地址。调试输出请直接用
  `HAL_UART_Transmit`（见 `freertos_start.c` 的 `Debug_Send`）。
