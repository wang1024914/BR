#include "app_freertos.h"

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

extern UART_HandleTypeDef huart1;

static TaskHandle_t s_heartbeat_task = NULL;

/*
 * 心跳任务：每 1 s 通过 USART1 输出一行，用来验证调度器和 HAL 时基都在工作。
 * 换成自己的业务任务时，注意：
 *   - 任务函数不能 return，必须死循环
 *   - 延时用 vTaskDelay()，不要用 HAL_Delay()（后者是忙等）
 */
static void vHeartbeatTask(void *argument)
{
    static const char banner[] = "\r\n[BR] FreeRTOS " tskKERNEL_VERSION_NUMBER " running\r\n";
    static const char tick_msg[] = "[BR] heartbeat\r\n";

    (void)argument;

    (void)HAL_UART_Transmit(&huart1, (uint8_t *)banner, sizeof(banner) - 1U, 100U);

    for (;;)
    {
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)tick_msg, sizeof(tick_msg) - 1U, 100U);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void App_FreeRTOS_Init(void)
{
    BaseType_t ret;

    ret = xTaskCreate(vHeartbeatTask,
                      "heartbeat",
                      256,          /* 栈深度，单位：字（256 字 = 1 KB） */
                      NULL,
                      2,            /* 优先级 */
                      &s_heartbeat_task);
    configASSERT(ret == pdPASS);
    (void)s_heartbeat_task;

    /* 启动调度器，正常情况下不会返回 */
    vTaskStartScheduler();

    /* 走到这里说明空闲任务/定时器任务创建失败（通常是堆不够） */
    configASSERT(0);
}

/*------------------------------------------------------------------
 * FreeRTOS 钩子
 *----------------------------------------------------------------*/
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    __disable_irq();
    __BKPT(0);
    for (;;) { }
}

void vApplicationMallocFailedHook(void)
{
    __disable_irq();
    __BKPT(0);
    for (;;) { }
}
