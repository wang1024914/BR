#include "freertos_start.h"

#include "board_config.h"
#include "chassis_control.h"
#include "dji_motor.h"
#include "m2006.h"
#include "Chassis_lift.h"
#include "climb.h"
#include "climb_config.h"
#include "remote_revice.h"
#include "vofa.h"

#if DEBUG_BANNER_ENABLE || DEBUG_HEARTBEAT_ENABLE
#include <string.h>
#endif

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

#define MOTOR_TASK_STACK       256U
#define MOTOR_TASK_PRIORITY    4U
#define MOTOR_TASK_PERIOD_MS   1U
TaskHandle_t motor_task_handle;
static void MotorTask(void *pvParameters);

#define REMOTE_TASK_STACK      256U
#define REMOTE_TASK_PRIORITY   4U
#define REMOTE_TASK_PERIOD_MS  2U
TaskHandle_t remote_task_handle;
static void RemoteTask(void *pvParameters);

#define CHASSIS_TASK_STACK     512U
#define CHASSIS_TASK_PRIORITY  5U
#define CHASSIS_TASK_PERIOD_MS 1U
TaskHandle_t chassis_task_handle;
static void ChassisTask(void *pvParameters);

#define VOFA_TASK_STACK        512U
#define VOFA_TASK_PRIORITY     1U
#define VOFA_TASK_PERIOD_MS    20U
TaskHandle_t vofa_task_handle;
static void VofaTask(void *pvParameters);

#define CLIMB_TASK_STACK       512U
#define CLIMB_TASK_PRIORITY    3U
#define CLIMB_TASK_PERIOD_MS   10U
TaskHandle_t climb_task_handle;
static void ClimbTask(void *pvParameters);

#if DEBUG_HEARTBEAT_ENABLE
#define DEBUG_HEARTBEAT_DIV    (DEBUG_HEARTBEAT_PERIOD_MS / DEBUG_TASK_PERIOD_MS)
_Static_assert((DEBUG_HEARTBEAT_DIV > 0U),
               "DEBUG_HEARTBEAT_PERIOD_MS must not be smaller than DEBUG_TASK_PERIOD_MS");
#endif

#if DEBUG_BANNER_ENABLE || DEBUG_HEARTBEAT_ENABLE
static void Debug_Send(const char *text);
#endif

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

    Vofa_Init(VOFA_MODE_JUSTFLOAT);
    Climb_Init();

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

    (void)xTaskCreate(ChassisTask,
                      "ChassisTask",
                      (configSTACK_DEPTH_TYPE)CHASSIS_TASK_STACK,
                      NULL,
                      (UBaseType_t)CHASSIS_TASK_PRIORITY,
                      &chassis_task_handle);

    (void)xTaskCreate(VofaTask,
                      "VofaTask",
                      (configSTACK_DEPTH_TYPE)VOFA_TASK_STACK,
                      NULL,
                      (UBaseType_t)VOFA_TASK_PRIORITY,
                      &vofa_task_handle);

    (void)xTaskCreate(ClimbTask,
                      "ClimbTask",
                      (configSTACK_DEPTH_TYPE)CLIMB_TASK_STACK,
                      NULL,
                      (UBaseType_t)CLIMB_TASK_PRIORITY,
                      &climb_task_handle);

    vTaskDelete(NULL);
}

/* 调试任务：验证调度器与 HAL 时基都在工作，同时给后续日志留输出口。 */
static void DebugTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();
#if DEBUG_HEARTBEAT_ENABLE
    uint32_t heartbeat_div = 0U;
#endif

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
        /* M2006 实际总线待确认，先停发；确认后再恢复 */
        // M2006_Update();
        Chassis_Lift_Update();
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

/* 麦轮底盘任务：遥控量到轮速的解算与 3508 发帧，周期与 PID 一拍对齐。 */
static void ChassisTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        Chassis_Control_Update();
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(CHASSIS_TASK_PERIOD_MS));
    }
}

/* VOFA+ 波形任务：3 个摇杆通道 + 4 个轮的 目标/实际/电流，共 15 通道。 */
static void VofaTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    float wave[15];
    DJI_Motor_t *motor;

    (void)pvParameters;

    for (;;)
    {
        wave[0] = (float)Elrs.left_y;
        wave[1] = (float)Elrs.right_x;
        wave[2] = (float)Elrs.left_x;

        for (uint8_t index = 0U; index < 4U; index++)
        {
            motor = DJI_Motor_Get_M3508(chassis_config.motor_id[index]);
            if (motor == NULL)
            {
                wave[3 + index * 3] = 0.0f;
                wave[4 + index * 3] = 0.0f;
                wave[5 + index * 3] = 0.0f;
            }
            else
            {
                wave[3 + index * 3] = (float)motor->target_speed;
                wave[4 + index * 3] = (float)motor->speed;
                wave[5 + index * 3] = (float)motor->current;
            }
        }

        Vofa_Send(wave, 15U);
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(VOFA_TASK_PERIOD_MS));
    }
}

#if DEBUG_BANNER_ENABLE || DEBUG_HEARTBEAT_ENABLE
/* 阻塞式发送一段字符串，仅供调试任务使用。 */
static void Debug_Send(const char *text)
{
    (void)HAL_UART_Transmit(DEBUG_UART_HANDLE,
                            (uint8_t *)text,
                            (uint16_t)strlen(text),
                            DEBUG_UART_TIMEOUT_MS);
}
#endif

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

/* 爬升任务：按键按 Doc/BR 遥控器控制规划书.md 分配——
 * E(ch[5]) 按下为上下楼梯模式；F(ch[6]) 1 档 = 上楼梯、2 档 = 下楼梯；
 * C(ch[8]) 无自锁启动键，按下沿触发所选动作；D(ch[10]) 停止 / 故障复位。
 * 启动键须先松开一次才允许触发，避免上电或重连遥控时自动开始。 */
static void ClimbTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    uint8_t start_prev = 1U;
    uint8_t stop_prev = 0U;
    uint8_t start_now;
    uint8_t stop_now;

    (void)pvParameters;

    for (;;)
    {
        start_now = (Elrs.ch[8] != 0) ? 1U : 0U;
        stop_now = (Elrs.ch[10] != 0) ? 1U : 0U;

        if ((start_now != 0U) && (start_prev == 0U) && (Elrs.E == CLIMB_MODE_STAIR))
        {
            if (Elrs.F == CLIMB_ACTION_UP)
            {
                if ((Climb_GetStage() == CLIMB_IDLE) || (Climb_GetStage() == CLIMB_DOWN_DONE))
                {
                    (void)Climb_Start();
                }
            }
            else if (Elrs.F == CLIMB_ACTION_DOWN)
            {
                if (Climb_GetStage() == CLIMB_DONE)
                {
                    (void)Climb_StartDown();
                }
            }
        }
        start_prev = start_now;

        if ((stop_now != 0U) && (stop_prev == 0U))
        {
            if (Climb_GetStage() == CLIMB_FAULT)
            {
                Climb_Init();
            }
            else
            {
                Climb_Stop();
            }
        }
        stop_prev = stop_now;

        Climb_Update();
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(CLIMB_TASK_PERIOD_MS));
    }
}
