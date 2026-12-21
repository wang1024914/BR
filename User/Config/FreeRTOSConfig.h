/*
 * FreeRTOS Kernel V11.3.1 (FreeRTOS-LTS 202604.01-LTS)
 * Configuration for STM32H723VGT6 / RoboCon BR
 *
 * 说明：
 *  - 时钟树里 HCLK = 275 MHz（SYSCLK 550 MHz，AHB /2），configCPU_CLOCK_HZ 直接用
 *    SystemCoreClock，SystemClock_Config() 之后 FreeRTOS 才启动，取值正确。
 *  - HAL 时基已经改成 TIM7（stm32h7xx_hal_timebase_tim.c），SysTick 完全归 FreeRTOS。
 *  - 本文件不使用 vPortSVCHandler/xPortPendSVHandler/xPortSysTickHandler 宏，
 *    三个异常在 Core/Src/stm32h7xx_it.c 的 USER CODE 段里显式调用。
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "stm32h7xx.h" /* SystemCoreClock、__disable_irq() */

/*-----------------------------------------------------------
 * 调度器基础配置
 *---------------------------------------------------------*/
#define configUSE_PREEMPTION                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configUSE_TICKLESS_IDLE                 0
#define configCPU_CLOCK_HZ                      (SystemCoreClock)
#define configTICK_RATE_HZ                      ((TickType_t)1000)
#define configMAX_PRIORITIES                    (8)
#define configMINIMAL_STACK_SIZE                ((uint16_t)128)
#define configMAX_TASK_NAME_LEN                 (16)
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_TIME_SLICING                  1
#define configUSE_TASK_NOTIFICATIONS            1

/*-----------------------------------------------------------
 * 异常入口安装检查（V11 新增，默认 1）
 *  - 本工程用"间接路由"：Core/Src/stm32h7xx_it.c 里的 SVC_Handler / PendSV_Handler
 *    只负责转发到 vPortSVCHandler() / xPortPendSVHandler()，向量表里装的是前者。
 *  - 若保持默认 1，xPortStartScheduler() 会断言"向量表项必须直接是
 *    vPortSVCHandler"，一旦不成立就触发 configASSERT（__BKPT + 死循环），
 *    现象是上电立即卡死、心跳和 CAN 都不动。所以这里必须显式置 0。
 *  - 若改成"直接路由"（向量表直接指向 port.c 的函数），再把这里改回 1。
 *---------------------------------------------------------*/
#define configCHECK_HANDLER_INSTALLATION        0

/*-----------------------------------------------------------
 * 同步原语
 *---------------------------------------------------------*/
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_QUEUE_SETS                    0
#define configQUEUE_REGISTRY_SIZE               8

/*-----------------------------------------------------------
 * 内存
 *---------------------------------------------------------*/
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configTOTAL_HEAP_SIZE                   ((size_t)(64 * 1024))
#define configAPPLICATION_ALLOCATED_HEAP        0
/* 堆大小是内核所有动态对象的唯一来源：任务栈、TCB、队列、信号量、软件定时器。
 * 64 KB 是按"6 个业务任务（栈合计约 12 KB）+ TCB/队列约 3 KB + 余量"估的，
 * 当前只有 2 个任务时约用掉 5.5 KB。Code/R1 用的是 75 KB，要完全对齐可改成 75。
 * 不够时会在 vApplicationMallocFailedHook() 的 __BKPT 停住。
 *
 * 注意：ucHeap 是静态数组，落在 DTCM（链接脚本的 .bss）。DTCM 占 128 KB，
 * 提到 64 KB 后 DTCM 约用 70 KB；DTCM 不能被 DMA 访问，DMA 缓冲区不要用
 * pvPortMalloc()，也别继续无脑加大堆，否则会把 DTCM 挤满。 */

/*-----------------------------------------------------------
 * 钩子与调试（调试期建议全开）
 *---------------------------------------------------------*/
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            1

/*-----------------------------------------------------------
 * 软件定时器
 *---------------------------------------------------------*/
#define configUSE_TIMERS                        1
#define configTIMER_TASK_PRIORITY               (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH                10
#define configTIMER_TASK_STACK_DEPTH            (configMINIMAL_STACK_SIZE * 2)

/*-----------------------------------------------------------
 * Cortex-M7 中断优先级（H7 实现 4 位）
 *  - 5..15 的中断可以调用 FromISR API
 *  - 0..4 的中断不会被临界区屏蔽，禁止调用任何 FreeRTOS API
 *---------------------------------------------------------*/
#define configPRIO_BITS                         4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/*-----------------------------------------------------------
 * 按需编译的 API（不打开会链接不到）
 *---------------------------------------------------------*/
#define INCLUDE_vTaskPrioritySet            1
#define INCLUDE_uxTaskPriorityGet           1
#define INCLUDE_vTaskDelete                 1
#define INCLUDE_vTaskSuspend                1
#define INCLUDE_xTaskDelayUntil             1
#define INCLUDE_vTaskDelay                  1
#define INCLUDE_xTaskGetSchedulerState      1
#define INCLUDE_xTaskGetCurrentTaskHandle   1
#define INCLUDE_uxTaskGetStackHighWaterMark 1

/*-----------------------------------------------------------
 * 断言：调试器里断在 __BKPT 上即可看到出错位置
 *---------------------------------------------------------*/
#define configASSERT(x)                                    \
    do {                                                   \
        if ((x) == 0) {                                    \
            __disable_irq();                               \
            __BKPT(0);                                     \
            for (;;) { }                                   \
        }                                                  \
    } while (0)

#endif /* FREERTOS_CONFIG_H */
