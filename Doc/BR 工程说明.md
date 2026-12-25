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
| FDCAN1 | **PD0 RX / PD1 TX** | Classic，1 Mbps | M3508 驱动电机（CN5） |
| FDCAN2 | **PB5 RX / PB6 TX** | Classic，1 Mbps | GM6020 转向电机（CN4） |
| FDCAN3 | PD12 RX / PD13 TX | Classic，1 Mbps | RS02 底盘升降（CN6） |

全部外设均**未开启** DMA，UART 也没有中断。FDCAN 的收发 FIFO 与 NVIC 已配好
（FDCAN1 RX 16 / FDCAN2/3 RX 8、三路 TX 32 帧，IT0 中断优先级 5），报文 RAM 偏移
分别为 0 / 194 / 356，接收走中断。详见第 5 节。

## 2.4 电源使能

板的供电是分三路受控的，引脚都在 GPIOC：

| 引脚 | 宏（`Core/Inc/main.h`） | 上电电平 | 开关器件 | 产生的轨 | 供什么 |
|---|---|---|---|---|---|
| **PC15** | `POWER_5V_EN` | **高** | TPS5450 | 受控 VCC_5V | CN2 / CN3 / CN6 的 5V（ELRS 等） |
| **PC13** | `POWER_OUT2_EN` | 低 | Q3 | VCC_OUT1 | CN4（CAN2 / GM6020 24V） |
| **PC14** | `POWER_OUT1_EN` | 低 | Q5 | VCC_OUT2 | CN5（CAN1 / M3508 24V） |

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

也就是说 **默认只开 5V，两路电机 24V 保持关闭**。需要给电机上电时，在控制层初始化里把
对应的 `POWER_OUTx_EN` 置高；调试阶段不上电也能安全地烧录和看心跳。

## 2.5 设备层（BSP + Motor）

从同目录的 `Code` 工程迁移而来，分层与它完全一致：

```
Control  上层控制        （尚未实现）
   ↓
Device/Motor   dji_motor.c  dm_motor.c  m2006.c
   ↓
BSP/bsp_can.c  逻辑总线 BSP_CAN_BUS_1/2/3 -> hfdcan1/2/3
   ↓
Core/Src/fdcan.c  HAL
```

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
(void)RS02_Init();       /* 注册 CAN3 扩展帧反馈 */
BSP_CAN_Start(BSP_CAN_BUS_1/2/3);   /* 最后启动总线与接收中断 */
```

使用方式（与 `Code` 的 `Dos/工程使用说明.pdf` 一致）：

```c
motor_3508.ID1.target_speed = 500;
CAN1_Send_DJI_Motor(&motor_3508.ID1, SPEED_CONTROL);
```

M2006 用单位接口，先使能再下发目标（`MotorTask` 会 1 kHz 自动跑闭环并发帧）：

```c
(void)M2006_SetEnabled(1U, true);
(void)M2006_SetAngleRad(1U, 0.0f);      /* 角度模式，rad */
(void)M2006_SetPositionRev(1U, 0.5f);   /* 位置模式，输出轴 rev */
(void)M2006_SetLinearMm(1U, 50.0f);     /* 位置模式，mm；需先配置 M2006_MM_PER_OUTPUT_REV */
(void)M2006_SetSpeedRadS(1U, 10.0f);    /* 速度模式，rad/s */
(void)M2006_SetCurrentA(1U, 2.0f);      /* 电流模式，A */

M2006_State_t state;
if (M2006_GetState(1U, &state) == M2006_OK) {
    /* state.online / position_rev / angle_rad / speed_rad_s / current_a ... */
}
```

**注意**：`CAN1/2/3_Send_DJI_Motor()` 需要周期调用（建议 1 ms）；反馈
（`ecd`/`speed`/`current`/`temperature`）在 CAN 中断里自动更新。
MotorTask 周期更新 M2006 和底盘升降，不自动发送其他 DJI 电机的控制帧。

### RS02 底盘升降

CAN3（CN6）上 ID 1 至 4 依次为右前、右后、左后、左前，夹爪方向为前。上电先由 `RS02_Init()` 注册反馈。首次升降前四角须位于机械最低位，首次使能后用四台电机的多圈机械角取零。

在同一电机任务中单次调用 `Chassis_Lift_Move(200.0f)` 请求相对零点 200 mm 的高度，返回值表示是否受理。用 `Chassis_Lift_At(200.0f)` 判断到位，下降用 `Chassis_Lift_Move(0.0f)`。`Chassis_Lift_Update()` 已接入 MotorTask，调用方无需重复调度。故障用 `Chassis_Lift_Fault()` 查询，运动中调用 `Chassis_Lift_Stop()` 会锁存停止并请求零速。零速下仍可能带力，复位前应先可靠支撑。

参数在 `User/Config/Chassis_lift_config.h`。RS02 内部速度闭环，控制周期 5 ms，限速 150 mm/s，加速度 250 mm/s²，轨迹减速度 200 mm/s²，预留制动响应 35 ms。四角高差限值 6 mm，位置和状态反馈时限 25 ms，单轴电流限制 4 A，转矩限制 4 N·m。

正式工程尚未绑定升降触发，上电不自动使能 RS02。

## 2.6 遥控接收（UART7 + ELRS/CRSF）

从 `Code` 工程**原样迁移**：`User/Device/Remote/remote_revice.c`（216 行）与 `.h`，
以及空占位的 `remote_control.c/h`（`Code` 里本来就是 0 字节）。两处代码逻辑未作任何修改。

### 数据通路

```
ELRS 接收机 --(ETH 3 脚 TX)--> CN2 4 脚 PE7(UART7_RX)
        UART7 420000 8N1
        DMA1_Stream0 循环接收 + IDLE 事件
        HAL_UARTEx_RxEventCallback()  -> 按字节找 0xC8 帧头、读长度、组整帧
        RC_Frame_Analysis()           -> 解析 16 通道，写 volatile ELRS_t Elrs
        2 ms RemoteTask 里调 RC_Receive()（正常立即返回，UART 出错时重挂 DMA）
```

上层直接读 `Elrs.right_x` / `Elrs.left_y` / `Elrs.A` 等联合体成员，不必记 `ch[]` 下标。

### 缓冲区位置（关键）

`remote_revice.c` 里的 `static uint8_t rx_buff[64]` 是 DMA 的目的地址。因为代码保持原样未改，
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

### 已知问题（原样迁移，暂未修）

1. `RC_Frame_Analysis()` 里 `int16_t channels[16]` 只赋值了 `[0..11]`，随后循环把 16 个都拷进
   `Elrs.ch[]`，所以 `ch[12..15]` 是栈上的随机值。
2. `RC_Start_DMA()` 清了 UART 错误标志，但没关 `USART_CR3_EIE`。连续流接收时一次 ORE
   就可能把 DMA 中止，建议按手册加上 `CLEAR_BIT(huart7.Instance->CR3, USART_CR3_EIE)`。
3. 摇杆死区判 `±5`、拨档阈值 594/1395、按键阈值 992，都在 CRSF 原始值域（172~1811）上，
   与 `ELRS_t` 注释暗示的语义不一致；死区实际几乎不起作用。
4. `Elrs` 是 `volatile` 结构体，跨任务/中断读写没有临界区保护，多字节成员可能被撕裂。

## 3. 任务

| 任务 | 栈（字） | 优先级 | 周期 | 作用 |
|---|---|---|---|---|
| StartTask | 256 | 1 | 一次性 | 创建其余任务后自删 |
| DebugTask | 512 | 1 | 10 ms | 上电横幅 + 1 s 心跳，验证调度器与 HAL 时基 |
| MotorTask | 256 | 4 | 1 ms | M2006 闭环及 RS02 底盘升降更新 |
| RemoteTask | 256 | 4 | 2 ms | 调 `RC_Receive()`，维持 UART7 DMA 接收 |

新增任务见 `AGENTS.md` 第 3 节。`configMAX_PRIORITIES = 8`，可用 0–7。

## 4. FreeRTOS 配置要点（`User/Config/FreeRTOSConfig.h`）

| 参数 | 值 | 说明 |
|---|---|---|
| `configTICK_RATE_HZ` | 1000 | 1 ms 一个 tick |
| `configTOTAL_HEAP_SIZE` | **64 KB** | 任务栈/TCB/队列/定时器全部来自 heap_4；当前 3 个任务约占 6.5 KB。堆是 DTCM 里的静态数组，不要无脑加大 |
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
7. **遥控已迁入**（`User/Device/Remote/`，UART7 PE7/PE8 @420000 + DMA1_Stream0 循环接收），
   4 条遗留缺陷见第 2.6 节末尾，均**未修**（按"原样迁移"的约定）。`Doc/BR 遥控器控制手册.md`
   尚未创建，改动遥控逻辑时需要补。其余四个串口用途仍未定义。
8. **DJI 发送接口每调用一次就发一整帧**（从 `Code` 原样继承）：`0x200/0x1FF/0x2FF`
   一帧承载 4 个电机，现在给单个电机调一次 `CANx_Send_DJI_Motor()` 就会整帧发出，
   其余 3 个 slot 仍是旧值。8 个电机接同一路 CAN 时会多出数倍总线负载，
   接控制层前建议改成“先填满 4 个 slot，再由一个任务统一发帧”。
   M2006 已换成独立驱动（`m2006.c`），由 `MotorTask` 1 kHz 统一组帧，不再有这个问题。
9. **M2006 驱动独占 0x200/0x1FF 控制帧**：`m2006.c` 每个周期整帧下发 4 个 slot。
   同一路 CAN 上如果还有 M3508 通过 `dji_motor.c` 发 `0x200/0x1FF`，两套驱动的
   整帧会互相覆盖。要么把 M3508 放到另一路 CAN，要么只保留一个 `0x200` 帧的
   owner（把两种电机合并到同一个发送函数里）。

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

## PowerDebugger 烧录

创芯工坊 PowerDebugger Wireless TX 可通过 CMSIS-DAP v2 和 SWD 烧录；连接、构建、Linux 权限、OpenOCD 命令及故障排查见 [README 的烧录章节](../README.md#使用-powerdebugger-烧录)。
