#include "freertos_start.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_can.h"
#include "board_config.h"
#include "pid.h"
#include "dji_motor.h"
#include "remote_revice.h"
#include "chassis_control.h"
#include "vofa.h"

#define START_TASK_STACK       256U
#define START_TASK_PRIORITY    1U
TaskHandle_t start_task_handle;
static void StartTask(void *pvParameters);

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

static void StartTask(void *pvParameters)
{
    (void)pvParameters;

    RC_Init();
    (void)BSP_CAN_Start(chassis_config.can_bus);
    DJI_Motor_Init();
    PID_User_Init();
    Vofa_Init(VOFA_MODE_JUSTFLOAT);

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

    vTaskDelete(NULL);
}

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

static void ChassisTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        BSP_CAN_Poll(chassis_config.can_bus);
        Chassis_Control_Update();
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(CHASSIS_TASK_PERIOD_MS));
    }
}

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

        for (uint8_t index = 0; index < 4; index++)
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

        Vofa_Send(wave, 15);
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(VOFA_TASK_PERIOD_MS));
    }
}
