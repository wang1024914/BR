#ifndef _FREERTOS_START_H_
#define _FREERTOS_START_H_

#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_hal.h"

/* 创建全部应用任务并启动调度器，正常情况下不返回。 */
void freertos_start(void);

extern TaskHandle_t start_task_handle;
extern TaskHandle_t debug_task_handle;
extern TaskHandle_t motor_task_handle;
extern TaskHandle_t remote_task_handle;
extern TaskHandle_t chassis_task_handle;
extern TaskHandle_t vofa_task_handle;

#endif
