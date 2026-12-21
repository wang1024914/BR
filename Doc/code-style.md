# BR 代码风格

本文件是 `AGENTS.md` 的展开版。新增代码前先读一遍，避免风格分裂。

## 1. 分层职责

| 目录 | 职责 | 不该出现的东西 |
|---|---|---|
| `User/Application` | 任务创建、调度入口、任务栈/优先级/周期宏 | 业务算法、外设寄存器操作 |
| `User/Config` | 所有可调参数、宏开关 | 函数实现、全局变量 |
| `User/Alogorithm` | 与硬件无关的纯算法（PID、滤波、换算） | 直接读写外设 |
| `User/Control` | 上层控制逻辑（底盘、机械臂…） | 寄存器级收发、参数硬编码 |
| `User/Device` | 外设驱动（CAN 电机、IMU、遥控…） | 控制决策、上层策略 |
| `Core` | CubeMX 生成层 | 任何业务代码（`USER CODE` 段除外） |

一句话：**控制层只做决定，设备层只做搬运，参数全部集中在 Config。**

## 2. 变量命名

| 类型 | 规则 | 示例 |
|---|---|---|
| 普通变量 | 小写下划线 | `target_speed` |
| 全局变量 | 小写下划线，必要时加模块前缀 | `chassis_velocity` |
| 结构体类型 | 大写 + `_t` | `PID_t`、`ELRS_t` |
| 宏 / 常量 | 全大写 + 下划线 | `DEBUG_UART_TIMEOUT_MS` |
| 函数 | 模块名_动作，大写开头用于对外接口 | `PID_Calc`、`RC_Receive` |
| 静态函数 | 小写动作 | `Debug_Send`、`RC_Start_DMA` |

## 3. config 文件写法

```c
/*============================== 底盘速度输出诊断 ==============================*/
#define CHASSIS_DIAGNOSTIC_LOG                1U      // 底盘诊断日志开关，1 输出/0 关闭
#define CHASSIS_VELOCITY_LOG_INTERVAL_MS      250U    // 底盘速度日志最小输出间隔，单位 ms；降低时会更占串口带宽

/*============================== 导航闭环诊断 ==============================*/
#define FIELD_NAV_DIAGNOSTIC_LOG              1U      // 导航诊断日志开关，1 输出/0 关闭
```

要求：

1. 名称与数值头部对齐，`//` 注释也对齐；
2. 注释写清 **单位**、**取值范围**、**改了会怎样**，不要只写"日志开关"；
3. 同一功能的参数连续排列，不同功能用 `/*===== 标题 =====*/` 分隔；
4. 命名带模块前缀，避免多个 config 文件撞名。

## 4. 函数与文件

- 一个函数只做一件事；超过 60 行考虑拆分。
- 内部函数一律 `static`，对外接口在头文件里声明。
- 头文件用 `#ifndef _XXX_H_ / #define / #endif`。
- 每个 `.c` 顶部注明模块用途；修改过的非平凡逻辑写一行注释说明"为什么"。
- 不要留注释掉的死代码；用 git 管历史。

## 5. 任务与并发

- 任务函数签名固定为 `static void XxxTask(void *pvParameters)`，且必须有 `for (;;)`。
- 周期任务用 `vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(PERIOD_MS))`。
- 任务内禁止 `HAL_Delay()`；需要短延时用 `vTaskDelay(1)`。
- 中断服务函数里只做"取数据 + 置标志"，处理放到任务里。
- 中断里调用 FreeRTOS API 必须用 `...FromISR` 版本，且该中断的 NVIC 优先级数值 ≥ 5。
- 跨任务共享变量加 `volatile`，多字节结构用临界区或队列保护。

## 6. 中断优先级约定（`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`）

| 优先级 | 用途 |
|---|---|
| 0–4 | 不允许调用任何 FreeRTOS API（如 FDCAN/UART 的 DMA 完成中断若走 0，只能置标志） |
| 5 | UART、FDCAN 接收中断（可调用 `FromISR` API） |
| 15 | TIM7 HAL 时基（实际由 `HAL_InitTick` 传入值决定） |

## 7. 提交前自检

```bash
cmake --preset Debug && cmake --build --preset Debug          # RTOS 形态
cmake --preset Debug -B build/Debug-NoRTOS -DBR_START_FREERTOS=OFF \
      && cmake --build build/Debug-NoRTOS                     # 裸机形态
```

两种形态都要能编译通过，且不新增告警。
