#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

/* 板级与调试参数。这里只放可调参数，不写逻辑。
 * 新增参数请沿用下方格式：按功能分组、用分隔线隔开、数值与注释对齐，
 * 并在注释里写清单位、取值范围以及修改后会产生什么效果。 */

#include "usart.h"

/*============================== 调试串口 ==============================*/
#define DEBUG_UART_HANDLE               (&huart1)                                 // 调试日志输出串口；改成 &huart2/&huart3/&huart6/&huart10 前先确认该串口已在 main.c 里初始化
#define DEBUG_UART_TIMEOUT_MS           20U                                       // 单次阻塞发送超时，单位 ms；115200 下约可发 200 字节，调大可容忍更低速率的调试串口

/*============================== 调试任务心跳 ==============================*/
#define DEBUG_BANNER_ENABLE             1U                                        // 上电横幅开关，1 输出/0 关闭；只在 DebugTask 首次运行时发送一次
#define DEBUG_HEARTBEAT_ENABLE          1U                                        // 心跳日志开关，1 输出/0 关闭；关闭后 DebugTask 仍按周期空转，不影响调度验证
#define DEBUG_HEARTBEAT_PERIOD_MS       1000U                                     // 心跳日志间隔，单位 ms；必须不小于 Application/freertos_start.c 里的 DEBUG_TASK_PERIOD_MS

#endif
