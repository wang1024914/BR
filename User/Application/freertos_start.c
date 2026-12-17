#include "freertos_start.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include "bsp_can.h"
#include "board_config.h"
#include "pid.h"
#include "dji_motor.h"
#include "remote_revice.h"
#include "chassis_control.h"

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

#define DEBUG_TASK_STACK       512U
#define DEBUG_TASK_PRIORITY    1U
#define DEBUG_TASK_PERIOD_MS   200U
TaskHandle_t debug_task_handle;
static void DebugTask(void *pvParameters);

extern UART_HandleTypeDef huart1;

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

    (void)xTaskCreate(DebugTask,
                      "DebugTask",
                      (configSTACK_DEPTH_TYPE)DEBUG_TASK_STACK,
                      NULL,
                      (UBaseType_t)DEBUG_TASK_PRIORITY,
                      &debug_task_handle);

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

static void DebugTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    char log_buf[128];
    int log_len;
    DJI_Motor_t *motor[4];

    (void)pvParameters;

    for (;;)
    {
        for (uint8_t index = 0U; index < 4U; index++)
        {
            motor[index] = DJI_Motor_Get_M3508(chassis_config.motor_id[index]);
        }

        log_len = snprintf(log_buf, sizeof(log_buf),
                           "rc y=%d x=%d w=%d | spd %d %d %d %d\r\n",
                           (int)Elrs.left_y, (int)Elrs.right_x, (int)Elrs.left_x,
                           motor[0] ? (int)motor[0]->speed : -1,
                           motor[1] ? (int)motor[1]->speed : -1,
                           motor[2] ? (int)motor[2]->speed : -1,
                           motor[3] ? (int)motor[3]->speed : -1);
        if (log_len > 0)
        {
            (void)HAL_UART_Transmit(&huart1, (uint8_t *)log_buf, (uint16_t)log_len, 50U);
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(DEBUG_TASK_PERIOD_MS));
    }
}
