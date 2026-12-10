# BR 工程说明

## 1. 芯片与时钟

| 项 | 值 |
|---|---|
| MCU | STM32H723VGTx（LQFP100，1 MB Flash） |
| 时钟源 | **HSE 24 MHz 外部晶振**（与同目录 `Code`、`R1` 一致；`HSE_VALUE=24000000`） |
| SYSCLK | 550 MHz（PLL1：M=3，N=68，FRACN=6144，P=1） |
| HCLK | 275 MHz（AHB /2） |
| APB1/2/3/4 | 137.5 MHz（各 /2） |
| FDCAN 内核时钟 | **HSE 24 MHz**（不经 PLL，`RCC_FDCANCLKSOURCE_HSE`） |
| HAL 时基 | TIM7 |
| RTOS 时基 | SysTick（1000 Hz） |
| 内存布局 | `.data/.bss` 全在 DTCMRAM（128 KB），当前占用 **70,384 B / 53.7%**；RAM_D1 320 KB、RAM_D2 32 KB 仍全空 |

## 2. 外设与引脚

| 外设 | 引脚 | 配置 | 备注 |
|---|---|---|---|
| USART1 | PB14 TX / PB15 RX | 115200 8N1 | 当前作为调试串口 |
| USART2 | PA2 TX / PA3 RX | 115200 8N1 | 用途待定 |
| USART3 | PB10 TX / PB11 RX | 115200 8N1 | 用途待定 |
| USART6 | PC6 TX / PC7 RX | 115200 8N1 | 用途待定 |
| USART10 | PE2 RX / PE3 TX | 115200 8N1 | 用途待定（PE2/PE3 用了两个不同 AF） |
| FDCAN1 | PA11 RX / PA12 TX | Classic，Normal | 电机总线候选 |
| FDCAN2 | PB12 RX / PB13 TX | Classic，Normal | 电机总线候选 |
| FDCAN3 | PD12 RX / PD13 TX | Classic，Normal | 电机总线候选 |

全部外设均**未开启** DMA，UART 也没有中断。FDCAN 的收发 FIFO 与 NVIC 已配好
（FDCAN1 RX 16 / FDCAN2/3 RX 8、三路 TX 32 帧，IT0 中断优先级 5），报文 RAM 偏移
分别为 0 / 194 / 356，接收走中断。详见第 5 节。

## 2.5 设备层（BSP + Motor）

从同目录的 `Code` 工程迁移而来，分层与它完全一致：

```
Control  上层控制        （尚未实现）
   ↓
Device/Motor   dji_motor.c  dm_motor.c
   ↓
BSP/bsp_can.c  逻辑总线 BSP_CAN_BUS_1/2/3 -> hfdcan1/2/3
   ↓
Core/Src/fdcan.c  HAL
```

| 文件 | 作用 |
|---|---|
| `User/BSP/bsp_can.c/h` | CAN 总线封装：长度↔DLC、发送、**每路最多 6 个接收回调**、中断内读空 FIFO0 并分发 |
| `User/Device/Motor/dji_motor.c/h` | M2006/M3508/GM6020：0x200 / 0x1FF / 0x2FF 三帧发送、0x201~0x20B 反馈映射、速度环与位置串级环 |
| `User/Device/Motor/dm_motor.c/h` | 达妙：MIT / 位置速度 / 位置速度电流三种模式、寄存器读写、启停/保存/清错 |
| `User/Alogorithm/pid.c/h` | 与 `Code` 同一套 PID，PID 参数统一在 `PID_User_Init()` 里初始化 |
| `User/Config/Motor_config.h` | 三种大疆电机的输出量程（原来定义在 `dji_motor.h`，为去掉 `pid.c → dji_motor.h` 的反向依赖而拆出） |

初始化调用顺序（`Core/Src/main.c` 的 `USER CODE 2`）：

```c
PID_User_Init();          /* 先给 PID 参数 */
DJI_Motor_Init();         /* 注册 DJI 反馈解析 */
DM_Motor_Init();          /* 注册 DM 反馈解析 */
BSP_CAN_Start(BSP_CAN_BUS_1/2/3);   /* 最后启动总线与接收中断 */
```

使用方式（与 `Code` 的 `Dos/工程使用说明.pdf` 一致）：

```c
motor_3508.ID1.target_speed = 500;
CAN1_Send_DJI_Motor(&motor_3508.ID1, SPEED_CONTROL);
```

**注意**：`CAN1/2/3_Send_DJI_Motor()` 需要周期调用（建议 1 ms）；反馈
（`ecd`/`speed`/`current`/`temperature`）在 CAN 中断里自动更新。
目前 `User/Application/freertos_start.c` 里还没有 `MotorTxTask`，所以上电后
**不会自动发帧**——接控制层时按 `AGENTS.md` 的模板加一个 1 ms 的任务即可。

## 3. 任务

| 任务 | 栈（字） | 优先级 | 周期 | 作用 |
|---|---|---|---|---|
| StartTask | 256 | 1 | 一次性 | 创建其余任务后自删 |
| DebugTask | 512 | 1 | 10 ms | 上电横幅 + 1 s 心跳，验证调度器与 HAL 时基 |

新增任务见 `AGENTS.md` 第 3 节。`configMAX_PRIORITIES = 8`，可用 0–7。

## 4. FreeRTOS 配置要点（`User/Config/FreeRTOSConfig.h`）

| 参数 | 值 | 说明 |
|---|---|---|
| `configTICK_RATE_HZ` | 1000 | 1 ms 一个 tick |
| `configTOTAL_HEAP_SIZE` | **64 KB** | 任务栈/TCB/队列/定时器全部来自 heap_4；当前 2 个任务约占 5.5 KB。堆是 DTCM 里的静态数组，不要无脑加大 |
| `configMAX_PRIORITIES` | 8 | 与 R1 对齐，便于代码互搬 |
| `configCHECK_FOR_STACK_OVERFLOW` | 2 | 溢出时停在 `vApplicationStackOverflowHook` 的 `__BKPT` |
| `configUSE_MALLOC_FAILED_HOOK` | 1 | 堆不够时停在 `vApplicationMallocFailedHook` |
| `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` | 5 | 数值 < 5 的中断不能调 FreeRTOS API |

## 5. 待办 / 已知问题

1. **FDCAN 配置与 `Code`/`R1` 对齐**：内核时钟取 HSE 24 MHz，
   `Prescaler=2`、`TimeSeg1=9`、`TimeSeg2=2` → 12 tq/bit、**1.000 Mbps**、采样点 83.3%；
   `AutoRetransmission=ENABLE`；RX FIFO0 = 16/8/8、TX FIFO = 32；
   报文 RAM 偏移 0 / 194 / 356；三路 IT0 中断优先级 5。
   验证手段见 `Test/FdcanBringup/`（内部回环，无需收发器）。
   **晶振起不来会直接卡死**：`HAL_RCC_OscConfig` 失败会进 `Error_Handler()`（关中断死循环），
   现象是程序像没运行。若怀疑晶振，先把 `.ioc` 的 RCC 源临时改回 HSI 复现排查。
2. **FDCAN 没有硬件滤波器**：靠全局滤波器"标准帧全部接受进 FIFO0，扩展帧与远程帧丢弃"。
   多电机总线若出现 FIFO 溢出，再按重点 ID 配 1~2 个标准滤波器。
3. **UART 全部只有轮询**：没有 DMA 也没有中断，做遥控/上位机接收前要补。
4. **`printf` 不可用**：`__io_putchar()` 无实现，调用 printf 会跳飞。目前调试输出走
   `HAL_UART_Transmit`。需要 printf 时，在 `User/Application` 下实现
   `int __io_putchar(int ch)` 重定向到 `DEBUG_UART_HANDLE` 即可。
5. **FLASH/DTCM 均无 Cache**：`MPU_Config()` 是 CubeMX 默认背景区配置，
   `SCB_EnableICache()/SCB_EnableDCache()` 没有调用，550 MHz 跑在无缓存状态。
   开 Cache 前需先给 DMA 缓冲区加 cache 维护。
6. **DMA 缓冲区不能放 DTCM**：当前链接脚本 `.bss` 全在 DTCMRAM，
   而 DMA1/DMA2 访问不到 DTCM。以后加 DMA 时，缓冲区要放到 RAM_D1/RAM_D2
   （在链接脚本里新增段并用 `__attribute__((section(...)))` 指定）。
7. 五个串口的用途尚未定义，`Doc/` 下还没有遥控器控制手册（本工程暂无遥控接收代码）。
8. **DJI 发送接口每调用一次就发一整帧**（从 `Code` 原样继承）：`0x200/0x1FF/0x2FF`
   一帧承载 4 个电机，现在给单个电机调一次 `CANx_Send_DJI_Motor()` 就会整帧发出，
   其余 3 个 slot 仍是旧值。8 个电机接同一路 CAN 时会多出数倍总线负载，
   接控制层前建议改成“先填满 4 个 slot，再由一个任务统一发帧”。

## 6. 自测工程（`Test/`）

硬件还没接齐时，先在这里单独验证一块硬件。每个子目录是一个**独立可执行固件**，
有自己的 `main()`，默认不参与主固件构建。

| 目录 | 验证内容 | 目标名 |
|---|---|---|
| `Test/FdcanBringup/` | FDCAN1 内部回环：位时序、FIFO、中断、收发一致性 | `br_fdcan_bringup` |

```bash
cmake -S . -B build/Debug-Test -DBR_BUILD_TESTS=ON \
      -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build/Debug-Test --target br_fdcan_bringup
# 产物：build/Debug-Test/Test/FdcanBringup/br_fdcan_bringup.elf
```

`FdcanBringup` 用内部回环模式，**不需要收发器和总线**，通过串口（USART1，115200）
打印 `tx/rx/mismatch/timeout` 统计。判读方法：

- `rx` 跟着 `tx` 涨、`mismatch=0` → 芯片侧正常；之后上真实总线若不通，
  问题在收发器、线序、120 Ω 终端电阻或对方波特率；
- `timeout` 一直涨而错误计数不动 → 位时序或内核时钟不对；
- 出现 bus-off / 错误计数增长 → 物理层问题。

## 7. 与 R1 的差异

| 项 | R1 | BR |
|---|---|---|
| FreeRTOS 内核位置 | `FreeRTOS/` 自带一份 | `Middlewares/FreeRTOS-Kernel`（LTS 202604.01 / V11.3.1） |
| 内核构建 | `FreeRTOS/CMakeLists.txt` 直接编源码 | `FreeRTOS/CMakeLists.txt` 编成 `freertos_kernel` 静态库 |
| RTOS 开关 | `R1_START_FREERTOS`，默认 OFF | `BR_START_FREERTOS`，默认 ON |
| 任务集 | 6 个业务任务（遥控/IMU/底盘/机械臂/电机发送/调试） | StartTask + DebugTask，业务任务待加 |
| 外设 | UART7+DMA、SPI2(IMU)、USB CDC、TIM3 PWM | 5×UART、3×FDCAN，无 DMA/SPI/USB/PWM |
| `printf` | 未实现 | 未实现 |
| CubeMX 固件包 | FW_H7 V1.12.1 | FW_H7 V1.13.1 |

两边的 `User/` 目录结构、config 写法、任务写法完全一致，源文件可以互搬。
