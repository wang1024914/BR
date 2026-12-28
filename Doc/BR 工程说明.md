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
| 内存布局 | `.data/.bss` 全在 DTCMRAM（128 KB），当前占用 **73,512 B / 56.1%**；RAM_D1 320 KB、RAM_D2 32 KB 仍全空 |

## 2. 外设与引脚

> 引脚按原理图核对过，依据《h7 易超凡版使用注意手册》（`/home/wcgood/资料/h7易超凡版使用注意手册.md`）。
> **不要照搬 CubeMX 模板默认值** —— 模板给的 `FDCAN1=PA11/PA12`、`FDCAN2=PB12/PB13`
> 与本板完全不符，现象是电机永远收不到反馈。

| 外设 | 引脚 | 配置 | 备注 |
|---|---|---|---|
| USART1 | PB14 TX / PB15 RX | 115200 8N1 | 当前作为调试串口 |
| USART2 | PA2 TX / PA3 RX | 115200 8N1 | 用途待定 |
| USART3 | PB10 TX / PB11 RX | 115200 8N1 | 用途待定 |
| USART6 | PC6 TX / PC7 RX | 115200 8N1 | 用途待定 |
| UART7 | **PE7 RX / PE8 TX** | **420000 8N1** + DMA1_Stream0 循环接收 | ELRS 遥控（CN2） |
| USART10 | PE2 RX / PE3 TX | 115200 8N1 | 用途待定（PE2/PE3 用了两个不同 AF） |
| FDCAN1 | **PD0 RX / PD1 TX** | Classic，1 Mbps | 4310 ID3 腕部、4340P ID6 夹爪升降（CN5） |
| FDCAN2 | **PB5 RX / PB6 TX** | Classic，1 Mbps | M2006 ID1 翻转、ID2 张合，M3508 ID3 伸缩、ID4～7 麦轮（CN4） |
| FDCAN3 | PD12 RX / PD13 TX | Classic，1 Mbps | RS02 底盘升降（CN6） |

UART7 使用循环 DMA 和空闲中断。FDCAN 的收发 FIFO 与 NVIC 已配好
（FDCAN1 RX 16 / FDCAN2/3 RX 8、三路 TX 32 帧，IT0 中断优先级 5），报文 RAM 偏移
分别为 0 / 194 / 356，接收走中断。详见第 5 节。

## 2.4 电源使能

板的供电是分三路受控的，引脚都在 GPIOC：

| 引脚 | 宏（`Core/Inc/main.h`） | 上电电平 | 开关器件 | 产生的轨 | 供什么 |
|---|---|---|---|---|---|
| **PC15** | `POWER_5V_EN` | **高** | TPS5450 | 受控 VCC_5V | CN2 / CN3 / CN6 的 5V（ELRS 等） |
| **PC13** | `POWER_OUT2_EN` | 低 | Q3 | VCC_OUT1 | CN4（CAN2 / 24V） |
| **PC14** | `POWER_OUT1_EN` | 低 | Q5 | VCC_OUT2 | CN5（CAN1 / 24V） |

**两个容易踩的点：**

1. **编号是交叉的**：`POWER_OUT2_EN`(PC13) 控制的是 `VCC_OUT1`，`POWER_OUT1_EN`(PC14) 控制的是
   `VCC_OUT2`。按名字直觉接会反。
2. **受控 5V 依赖 24V 输入**：VCC_5V 由 TPS5450 从 VCC_IN(24V) 降压得到。只插 USB 时
   只有常供的 VCC_5VS（给 MCU 和 CAN 收发器），**CN2 上的 ELRS 不会亮也不会发数据**。

上电顺序按手册来：先用 `HAL_GPIO_WritePin()` 把电平锁死（此时引脚还是输入态，写 BSRR 只改 ODR），
再 `HAL_GPIO_Init()` 切成推挽输出，避免配置瞬间的毛刺。`MX_GPIO_Init()` 里就是这么写的：

```c
HAL_GPIO_WritePin(GPIOC, POWER_OUT2_EN_Pin|POWER_OUT1_EN_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(GPIOC, POWER_5V_EN_Pin, GPIO_PIN_SET);
GPIO_InitStruct.Pin = POWER_OUT2_EN_Pin|POWER_OUT1_EN_Pin|POWER_5V_EN_Pin;
GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
```

PC13、PC14 始终保持低电平，电机使用独立电源。接通电机电源后，伸缩轴可自动前伸寻端。

## 2.5 设备层（BSP + Motor）

`MotorTask` 每 1 ms 更新 CAN2 电流、4310、底盘升降和夹爪。夹爪通过 `Sky_extension`、`Sky_lift`、`Sky_gripper` 和 `Sky_pickup` 完成初始化、拾取、放置与塔上翻转。4310 和 4340P 分别由 `dm4310_v12` 和 `dm4340p` 驱动。

| 文件 | 作用 |
|---|---|
| `User/BSP/bsp_can.c/h` | CAN 总线封装：长度↔DLC、发送、**每路最多 6 个接收回调**、中断内读空 FIFO0 并分发 |
| `User/Device/Motor/dji_motor.c/h` | M3508/GM6020：0x200 / 0x1FF / 0x2FF 三帧发送、0x201~0x20B 反馈映射、速度环与位置串级环 |
| `User/Device/Motor/dm_motor.c/h` | 达妙：MIT / 位置速度 / 位置速度电流三种模式、寄存器读写、启停/保存/清错 |
| `User/Device/Motor/m2006.c/h` | M2006/C610：0x200 / 0x1FF 批量发送、0x201~0x208 环形队列接收、电流/速度/位置/角度四模式、反馈超时保护、多圈与回零 |
| `User/Alogorithm/pid.c/h` | 与 `Code` 同一套 PID，M3508/GM6020 参数在 `PID_User_Init()` 里初始化 |
| `User/Config/Motor_config.h` | 大疆电机输出量程 + M2006 机械参数、总线/电机表、1 kHz PID 参数 |

初始化调用顺序（`Core/Src/main.c` 的 `USER CODE 2`）：

```c
PID_User_Init();          /* 先给 PID 参数 */
DJI_Motor_Init();         /* 注册 DJI 反馈解析 */
DM_Motor_Init();          /* 注册 DM 反馈解析 */
(void)M2006_Init();       /* 注册 M2006 反馈队列，按 Motor_config.h 建电机表 */
Sky_Gripper_Init();      /* 初始化夹爪并注册 CAN1 两个达妙驱动 */
(void)RS02_Init();       /* 注册 CAN3 扩展帧反馈 */
BSP_CAN_Start(BSP_CAN_BUS_1/2/3);   /* 最后启动总线与接收中断 */
```

### CAN2 行走接口

夹爪和麦轮共用 CAN2。启动时 `DJI_Motor_Init()` 登记四轮反馈，`M2006_Init()` 登记 ID1～3。三路 CAN 各启动一次。PC13、PC14 由 GPIO 初始化置低，电机独立供电。`StartTask` 中初始化爬楼和 VOFA+，随后创建任务。

| 帧 ID | 第 1 槽 | 第 2 槽 | 第 3 槽 | 第 4 槽 |
|---|---|---|---|---|
| 0x200 | ID1 翻转 | ID2 张合 | ID3 伸缩 | ID4 左前 |
| 0x1FF | ID5 右后 | ID6 右前 | ID7 左后 | 零 |

`MotorTask` 每 1 ms 调用 `Chassis_Control_Update(wheels)` 计算四轮电流，再由 `M2006_UpdateWithWheels(wheels)` 统一组帧。发送间隔为 `CAN2_GROUP_TX_DIV` 个周期，当前为 2 ms。不要再从其他任务向 CAN2 发送同一组电流帧。七台同时工作时需实测反馈间隔与发送错误计数。

遥控失联或任一轮超过 `CHASSIS_WHEEL_TIMEOUT_MS` 未反馈时，四轮电流清零。ID1～3 的电流由各自控制器决定。轮速 PID 位于 `User/Alogorithm/pid.c`，轮序、方向和补偿位于 `User/Config/board_config.c`。

### RS02 底盘升降

CAN3（CN6）上 ID 1 至 4 依次为右前、右后、左后、左前，夹爪方向为前。上电先由 `RS02_Init()` 注册反馈。首次升降前四角须位于机械最低位，首次使能后用四台电机的多圈机械角取零。

在同一电机任务中单次调用 `Chassis_Lift_Move(200.0f)` 请求相对零点 200 mm 的高度，返回值表示是否受理。用 `Chassis_Lift_At(200.0f)` 判断到位，下降用 `Chassis_Lift_Move(0.0f)`。`Chassis_Lift_Update()` 已接入 MotorTask，调用方无需重复调度。故障用 `Chassis_Lift_Fault()` 查询，运动中调用 `Chassis_Lift_Stop()` 会锁存停止并请求零速。零速下仍可能带力，复位前应先可靠支撑。

参数在 `User/Config/Chassis_lift_config.h`。RS02 内部速度闭环，控制周期 5 ms，限速 150 mm/s，加速度 250 mm/s²，轨迹减速度 200 mm/s²，预留制动响应 35 ms。四角高差限值 6 mm，位置和状态反馈时限 25 ms，单轴电流限制 4 A，转矩限制 4 N·m。

普通放置和塔上翻转共用 260 mm 底盘目标，上电不自动使能 RS02。

## 2.6 遥控接收（UART7 + ELRS/CRSF）

操作和触发条件见 [BR 遥控器控制手册](BR%20遥控器控制手册.md)。

### 数据通路

```
ELRS 接收机 --(ETH 3 脚 TX)--> CN2 4 脚 PE7(UART7_RX)
        UART7 420000 8N1
        DMA1_Stream0 循环接收 + 半满、全满和 IDLE 事件
        HAL_UARTEx_RxEventCallback()  -> 按字节找 0xC8 帧头、读长度、组整帧，CRC 错误时保留后续帧头
        RC_Frame_Analysis()           -> 解析校验通过的前 12 通道，保留通道清零，写 volatile ELRS_t Elrs
        2 ms RemoteTask 里调 RC_Receive()（正常立即返回，UART 出错时重挂 DMA）
```

上层直接读 `Elrs.right_x` / `Elrs.left_y` / `Elrs.A` 等联合体成员，不必记 `ch[]` 下标。

### 缓冲区位置（关键）

`remote_revice.c` 里的 `static uint8_t rx_buff[64]` 是 DMA 的目的地址。
它的落点是靠**链接脚本**决定的：`STM32H723xG_flash.ld` 里新增了 `.dma_buffer` 段（放在 **RAM_D2**），
并把 `.bss.rx_buff` 从 `.bss` 的通配里抢过来。

```ld
.dma_buffer (NOLOAD) :
{
  . = ALIGN(32);
  *(.dma_buffer)
  *(.dma_buffer*)
  *(.bss.rx_buff)
  . = ALIGN(32);
} >RAM_D2
```

验证：

```bash
arm-none-eabi-nm build/Debug/BR.elf | grep rx_buff
# 期望 30000000 b rx_buff   （RAM_D2；若显示 2000xxxx 说明落回 DTCM，DMA 收不到数据）
```

> ⚠️ 这段是**按变量名耦合**的：如果以后把 `rx_buff` 改名，必须同步改链接脚本，
> 否则它会静默落回 DTCM，现象是"DMA 启动正常却一帧都收不到"。

夹爪在短临界区中读取按键与帧计数，消费 C 键上升沿。摇杆通道 1～4 统一减 992。E/F 保留三档，A/B/C/D 解码为 0/1。底盘分支 37c8862 的规划为通道 1 自旋、通道 4 平移。方块动作期间仍可手动控制麦轮。

## 3. 任务

| 任务 | 栈（字） | 优先级 | 周期 | 作用 |
|---|---|---|---|---|
| StartTask | 256 | 1 | 一次性 | 创建其余任务后自删 |
| DebugTask | 512 | 1 | 10 ms | 默认不创建，USART1 留给 VOFA+ |
| MotorTask | 512 | 4 | 1 ms | 夹爪、四轮、爬楼、RS02 升降和 CAN2 组帧 |
| VofaTask | 512 | 1 | 20 ms | USART1 输出摇杆及四轮波形 |
| RemoteTask | 256 | 4 | 2 ms | 调 `RC_Receive()`，维持 UART7 DMA 接收 |

新增任务见 `AGENTS.md` 第 3 节。`configMAX_PRIORITIES = 8`，可用 0–7。

## 4. FreeRTOS 配置要点（`User/Config/FreeRTOSConfig.h`）

| 参数 | 值 | 说明 |
|---|---|---|
| `configTICK_RATE_HZ` | 1000 | 1 ms 一个 tick |
| `configTOTAL_HEAP_SIZE` | **64 KB** | 任务栈/TCB/队列/定时器全部来自 heap_4。堆是 DTCM 里的静态数组，不要无脑加大 |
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
2. 标准帧进入 FIFO0，CAN3 因注册了 RS02 回调而额外接收扩展帧。
3. UART7 使用 DMA，缓冲区位置见第 2.6 节。
4. **`printf` 不可用**：`__io_putchar()` 无实现，调用 printf 会跳飞。目前调试输出走
   `HAL_UART_Transmit`。需要 printf 时，在 `User/Application` 下实现
   `int __io_putchar(int ch)` 重定向到 `DEBUG_UART_HANDLE` 即可。
5. **FLASH/DTCM 均无 Cache**：`MPU_Config()` 是 CubeMX 默认背景区配置，
   `SCB_EnableICache()/SCB_EnableDCache()` 没有调用，550 MHz 跑在无缓存状态。
   开 Cache 前需先给 DMA 缓冲区加 cache 维护。
6. **DMA 缓冲区不能放 DTCM**：当前链接脚本 `.bss` 全在 DTCMRAM，
   而 DMA1/DMA2 访问不到 DTCM。以后加 DMA 时，缓冲区要放到 RAM_D1/RAM_D2
   （在链接脚本里新增段并用 `__attribute__((section(...)))` 指定）。
7. 合并底盘更新时，保留第 2.5 节的 CAN2 组帧顺序和低电平供电配置。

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
| 任务集 | 6 个业务任务（遥控/IMU/底盘/机械臂/电机发送/调试） | StartTask、DebugTask、MotorTask、RemoteTask、VofaTask |
| 外设 | UART7+DMA、SPI2(IMU)、USB CDC、TIM3 PWM | 5×UART、3×FDCAN，UART7 DMA，无 SPI/USB/PWM |
| `printf` | 未实现 | 未实现 |
| CubeMX 固件包 | FW_H7 V1.12.1 | FW_H7 V1.13.1 |

两边的 `User/` 目录结构、config 写法、任务写法完全一致，源文件可以互搬。

## PowerDebugger 烧录

创芯工坊 PowerDebugger Wireless TX 可通过 CMSIS-DAP v2 和 SWD 烧录；连接、构建、Linux 权限、OpenOCD 命令及故障排查见 [README 的烧录章节](../README.md#使用-powerdebugger-烧录)。
