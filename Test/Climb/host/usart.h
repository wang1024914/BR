#pragma once
#include "fdcan.h"
typedef struct { int Instance; void *hdmarx; } UART_HandleTypeDef;
extern UART_HandleTypeDef huart7;
#define UART7 7
#define HAL_OK 0
#define __HAL_UART_CLEAR_PEFLAG(x) ((void)0)
#define __HAL_UART_CLEAR_FEFLAG(x) ((void)0)
#define __HAL_UART_CLEAR_NEFLAG(x) ((void)0)
#define __HAL_UART_CLEAR_OREFLAG(x) ((void)0)
#define __HAL_UART_CLEAR_IDLEFLAG(x) ((void)0)
#define __HAL_DMA_DISABLE_IT(x,y) ((void)0)
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
