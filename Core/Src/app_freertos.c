#include "app_freertos.h"

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "freertos_start.h"

void App_FreeRTOS_Init(void)
{
    freertos_start();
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
