# AGENTS.md — BR 工程约定

> 通用规则（系统操作禁令、config 格式、FreeRTOS 任务风格、H723 硬件约定、
> 跨工程迁移陷阱）见工作区级 [`../AGENTS.md`](../AGENTS.md)。
> 本文件只写 BR 的差异部分。

本文件给所有参与本工程的 AI/人类协作者看。骨架与 `2027Robocon/R1` 一致。

## 系统操作

禁止批量删除文件或目录。不要使用：

- `del /s`
- `rd /s`
- `rmdir /s`
- `Remove-Item -Recurse`
- `rm -rf`

需要删除文件时，只能删除一个或多个明确路径的文件。正确示例：

```bash
rm a.txt b.txt
```

如果要批量删除文件，应停止操作并向用户请求，让用户手动删除。

## 代码风格

### 1. 分层

`User/Control` 下是上层控制逻辑，对应的参数和逻辑分支配置一律放 `User/Config`。
`User/Device` 下只做设备收发与状态维护，不做控制决策。
`User/Application` 只负责任务创建与调度，不放业务算法。

### 2. config 文件格式

参数头部对齐，每个参数后都要加注释，说明单位、取值范围，以及"怎么改会有什么效果"。
同一功能的参数放在一起，不同功能之间用分隔线隔开。参考 `User/Config/board_config.h`：

```
/*============================== 调试串口 ==============================*/
#define DEBUG_UART_HANDLE               (&huart1)                                 // 调试日志输出串口；改成 &huart2/... 前先确认该串口已在 main.c 里初始化
#define DEBUG_UART_TIMEOUT_MS           20U                                       // 单次阻塞发送超时，单位 ms；115200 下约可发 200 字节
```

### 3. FreeRTOS 任务

新增任务的风格与 `User/Application/freertos_start.c` 完全一致：在文件顶部用宏定义
栈大小、优先级、周期，紧跟任务句柄与任务函数原型，最后由 `StartTask` 统一创建。

```c
#define REMOTE_TASK_STACK      256U
#define REMOTE_TASK_PRIORITY   4U
#define REMOTE_TASK_PERIOD_MS  2U
TaskHandle_t remote_task_handle;
static void RemoteTask(void *pvParameters);

/* 然后在 StartTask() 里统一创建 */
(void)xTaskCreate(RemoteTask,
                  "RemoteTask",
                  (configSTACK_DEPTH_TYPE)REMOTE_TASK_STACK,
                  NULL,
                  (UBaseType_t)REMOTE_TASK_PRIORITY,
                  &remote_task_handle);

static void RemoteTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(REMOTE_TASK_PERIOD_MS));
    }
}
```

约束：

- 任务函数不能 `return`，必须是死循环。
- 周期任务用 `vTaskDelayUntil`，不要用 `vTaskDelay`。
- 不要在任务里调用 `HAL_Delay()`（HAL 阻塞时基与调度器无关，会白白占着 CPU）。
- 优先级上限：`configMAX_PRIORITIES = 8`，可用 0..7。
- 中断里只能用带 `FromISR` 后缀的 API，且该中断优先级数值必须 ≥ 5
  （`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`）。

### 4. 新增源文件

新增 `.c` 必须在 `User/CMakeLists.txt` 里登记；新增带头文件的目录，也要补一条
`target_include_directories`。不要用 `file(GLOB ...)`。

## 注意事项

1. **遥控器命名**：如果之后加入遥控接收，通道命名统一用下面这个联合体
   （与 R1 一致），并且修改遥控控制逻辑后同步到
   `Doc/BR 遥控器控制手册.md`。本工程目前**没有**遥控接收代码，该手册尚未创建。

```c
typedef union
{
    int16_t ch[16];

    struct
    {
        int16_t right_x;      /* ch[0]  右摇杆 X */
        int16_t right_y;      /* ch[1]  右摇杆 Y */
        int16_t left_y;       /* ch[2]  左摇杆 Y */
        int16_t left_x;       /* ch[3]  左摇杆 X */
        int16_t A;            /* ch[4]  开关 A */
        int16_t E;            /* ch[5]  开关 E */
        int16_t F;            /* ch[6]  开关 F */
        int16_t B;            /* ch[7]  开关 B */
        int16_t C;            /* ch[8]  开关 C */
        int16_t S2;           /* ch[9]  旋钮 S2 */
        int16_t D;            /* ch[10] 开关 D */
        int16_t S1;           /* ch[11] 旋钮 S1 */
        int16_t reserve_12;   /* ch[12] 暂未定义 */
        int16_t reserve_13;   /* ch[13] 暂未定义 */
        int16_t reserve_14;   /* ch[14] 暂未定义 */
        int16_t reserve_15;   /* ch[15] 暂未定义 */
    };
} ELRS_t;
```

如果遥控控制逻辑有冲突，及时告知用户。

2. **新增功能前先问**：在开始写代码之前，先让用户选择：

   - 第一种：先在 `Test/` 下建最小验证工程，单独写接口，不污染其他目录；
   - 第二种：直接在主目录里修改，不先在 `Test/` 验证。

3. **CubeMX 边界**：`Core/` 下非 `USER CODE` 段的内容会被重新生成覆盖。
   外设配置只改 `BR.ioc`，业务代码只放 `User/`。
