#include "freertos_start.h"

#include <string.h>

#include "board_config.h"
#include "m2006.h"
#include "Chassis_lift.h"
#include "dm4310_v12.h"
#include "Sky_gripper.h"
#include "remote_revice.h"

/*
 * 任务定义风格（与 2027Robocon/R1 保持一致，新增任务照此办理）：
 *   1) 在文件顶部用宏定义栈大小、优先级、周期；
 *   2) 任务句柄和任务函数原型紧跟在宏后面；
 *   3) 所有任务由 StartTask 统一创建，业务任务内部不再创建任务；
 *   4) 任务体用 vTaskDelayUntil 保持固定周期，不要用 vTaskDelay。
 */

#define START_TASK_STACK       256U
#define START_TASK_PRIORITY    1U
TaskHandle_t start_task_handle;
static void StartTask(void *pvParameters);

#define DEBUG_TASK_STACK       512U
#define DEBUG_TASK_PRIORITY    1U
#define DEBUG_TASK_PERIOD_MS   10U
TaskHandle_t debug_task_handle;
static void DebugTask(void *pvParameters);

#define MOTOR_TASK_STACK       512U
#define MOTOR_TASK_PRIORITY    4U
#define MOTOR_TASK_PERIOD_MS   1U
TaskHandle_t motor_task_handle;
static void MotorTask(void *pvParameters);

#define REMOTE_TASK_STACK      256U
#define REMOTE_TASK_PRIORITY   4U
#define REMOTE_TASK_PERIOD_MS  2U
TaskHandle_t remote_task_handle;
static void RemoteTask(void *pvParameters);

#define DEBUG_HEARTBEAT_DIV    (DEBUG_HEARTBEAT_PERIOD_MS / DEBUG_TASK_PERIOD_MS)
_Static_assert((DEBUG_HEARTBEAT_DIV > 0U),
               "DEBUG_HEARTBEAT_PERIOD_MS must not be smaller than DEBUG_TASK_PERIOD_MS");

static void Debug_Send(const char *text);

/* FreeRTOS 入口，在 HAL 与外设初始化完成后由 main() 调用。 */
void freertos_start(void)
{
    (void)xTaskCreate(StartTask,
                      "StartTask",
                      (configSTACK_DEPTH_TYPE)START_TASK_STACK,
                      NULL,
                      (UBaseType_t)START_TASK_PRIORITY,
                      &start_task_handle);

    vTaskStartScheduler();
}

/* 一次性创建全部应用任务，然后释放自己的栈。 */
static void StartTask(void *pvParameters)
{
    (void)pvParameters;

    (void)xTaskCreate(DebugTask,
                      "DebugTask",
                      (configSTACK_DEPTH_TYPE)DEBUG_TASK_STACK,
                      NULL,
                      (UBaseType_t)DEBUG_TASK_PRIORITY,
                      &debug_task_handle);

    (void)xTaskCreate(MotorTask,
                      "MotorTask",
                      (configSTACK_DEPTH_TYPE)MOTOR_TASK_STACK,
                      NULL,
                      (UBaseType_t)MOTOR_TASK_PRIORITY,
                      &motor_task_handle);

    (void)xTaskCreate(RemoteTask,
                      "RemoteTask",
                      (configSTACK_DEPTH_TYPE)REMOTE_TASK_STACK,
                      NULL,
                      (UBaseType_t)REMOTE_TASK_PRIORITY,
                      &remote_task_handle);

    vTaskDelete(NULL);
}

/* 调试任务：验证调度器与 HAL 时基都在工作，同时给后续日志留输出口。 */
static void DebugTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    uint32_t heartbeat_div = 0U;

    (void)pvParameters;

#if DEBUG_BANNER_ENABLE
    Debug_Send("\r\n[BR] FreeRTOS " tskKERNEL_VERSION_NUMBER " running\r\n");
#endif

    for (;;)
    {
#if DEBUG_HEARTBEAT_ENABLE
        if (heartbeat_div == 0U)
        {
            Debug_Send("[BR] heartbeat\r\n");
        }
        heartbeat_div = (heartbeat_div + 1U) % DEBUG_HEARTBEAT_DIV;
#endif

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(DEBUG_TASK_PERIOD_MS));
    }
}

/* 电机任务：固定 1 kHz 收反馈、跑闭环、发 CAN，周期与 PID 参数标定绑定。 */
static void MotorTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        M2006_Update();
        DM4310_V12_Update();
        Chassis_Lift_Update();
        Sky_Gripper_Update();
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS));
    }
}


/* 遥控接收任务：正常情况下 RC_Receive() 立即返回，UART 出错时它会重挂 DMA。 */
static void RemoteTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        RC_Receive();
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(REMOTE_TASK_PERIOD_MS));
    }
}

/* 阻塞式发送一段字符串，仅供调试任务使用。 */
static void Debug_Send(const char *text)
{
    (void)HAL_UART_Transmit(DEBUG_UART_HANDLE,
                            (uint8_t *)text,
                            (uint16_t)strlen(text),
                            DEBUG_UART_TIMEOUT_MS);
}

/* 任务栈溢出时停在调试器友好的状态。 */
void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    (void)task_name;

    taskDISABLE_INTERRUPTS();
    __BKPT(0);

    for (;;)
    {
    }
}

/* 动态内存分配失败（通常是 configTOTAL_HEAP_SIZE 不够）时停住。 */
void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    __BKPT(0);

    for (;;)
    {
    }
}
