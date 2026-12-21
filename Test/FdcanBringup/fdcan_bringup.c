/**
  ******************************************************************************
  * @file    fdcan_bringup.c
  * @brief   FDCAN 内部回环自测固件（独立程序，不参与主固件构建）
  ******************************************************************************
  *
  * 目的：在没有收发器、没有总线的桌面上，先证明"MCU + HAL + 位时序 + FIFO +
  *       中断"这条链路是通的。内部回环模式会把发出的帧直接送回自己的接收
  *       通道，所以不需要任何外部接线。
  *
  * 结果怎么读：
  *   PASS  —— 说明芯片侧完全正常。之后上真实总线若仍不通，问题就在收发器、
  *            线序、120R 终端电阻或对方节点的波特率，与 MCU 配置无关。
  *   FAIL 且 timeout 一直涨、错误计数不涨 —— 多半是位时序与目标波特率不对，
  *            或 24 MHz 晶振实际频率不是 24 MHz。
  *   FAIL 且出现 bus-off / 错误计数增长 —— 更像是收发器或物理层的问题。
  *
  * 前提：BR.ioc 与 Core/Src/fdcan.c 已按 1 Mbps 配好
  *       （FDCAN 内核时钟 = HSE 24 MHz，P=2、TS1=9、TS2=2 -> 12 tq/bit、采样点 83.3%）。
  *
  * 注意：如果本自测在"无外部接线"的情况下仍然失败，优先怀疑两件事：
  *       ① 24 MHz 晶振没起振（HAL_RCC_OscConfig 会返回错误，卡在 Error_Handler）；
  *       ② 位时序与目标波特率不一致。
  *
  * 调试输出走 USART1（115200 8N1）。
  ******************************************************************************
  */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "usart.h"

/*============================== 自测参数 ==============================*/
#define BRINGUP_EXPECT_BAUD        1000000UL   // 期望波特率，仅用于打印；实际值由 fdcan.c 的位时序决定
#define BRINGUP_TX_STD_ID          0x123UL     // 自测帧的标准帧 ID，避免与常见电机 ID 冲突
#define BRINGUP_TX_DLC             8U          // 自测帧长度，固定 8 字节便于逐字节比对
#define BRINGUP_RX_TIMEOUT_MS      50U         // 单帧等待回环接收的超时，单位 ms；1 Mbps 下单帧约 0.13 ms
#define BRINGUP_REPORT_EVERY       10U         // 每多少帧打印一次统计，1 表示每帧都打印

/*============================== 自测状态 ==============================*/
static uint32_t tx_ok;
static uint32_t tx_fail;
static uint32_t rx_ok;
static uint32_t rx_mismatch;
static uint32_t rx_timeout;
static uint32_t err_events;
static uint32_t last_error_status;
static uint8_t  tx_seq;
static uint8_t  last_tx_data[8];

/* 中断 -> 主循环传递的帧，只由 ISR 写、主循环读 */
static volatile uint8_t  rx_ready;
static volatile uint32_t rx_id;
static volatile uint32_t rx_dlc;
static volatile uint8_t  rx_data[8];

static void bringup_log(const char *fmt, ...);
static void SystemClock_Config(void);
static uint8_t bringup_can_init(void);
static uint8_t bringup_run_once(void);
static void bringup_report(void);

/*------------------------------------------------------------------------------
 * 调试输出：只用 vsnprintf 组包再阻塞发送，不要用 printf。
 * Core/Src/syscalls.c 的 _write() 依赖 __io_putchar()，后者没有实现，
 * 一旦调用 printf 会跳到 0 地址。
 *----------------------------------------------------------------------------*/
static void bringup_log(const char *fmt, ...)
{
    static char line[160];
    va_list args;
    int len;

    va_start(args, fmt);
    len = vsnprintf(line, sizeof(line) - 2, fmt, args);
    va_end(args);

    if (len < 0)
    {
        return;
    }
    if (len > (int)(sizeof(line) - 2))
    {
        len = (int)(sizeof(line) - 2);
    }

    line[len++] = '\r';
    line[len++] = '\n';

    (void)HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)len, 50U);
}

/*------------------------------------------------------------------------------
 * 时钟配置：内容与 Core/Src/main.c 里的 SystemClock_Config() 完全一致。
 * 本固件不编译 main.c（它自带 main()），所以这里复制一份；改了时钟树要两处同改。
 *----------------------------------------------------------------------------*/
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 3;
    RCC_OscInitStruct.PLL.PLLN = 68;
    RCC_OscInitStruct.PLL.PLLP = 1;
    RCC_OscInitStruct.PLL.PLLQ = 2;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 6144;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                                |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
    {
        Error_Handler();
    }
}

/*------------------------------------------------------------------------------
 * 初始化 FDCAN1 为内部回环模式
 * 先用 MX_FDCAN1_Init() 应用主固件里那套正式参数，再只把模式改成内部回环，
 * 重新 Init 一次，这样测的就是正式配置本身。
 *----------------------------------------------------------------------------*/
static uint8_t bringup_can_init(void)
{
    MX_FDCAN1_Init();

    hfdcan1.Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
    {
        return 0U;
    }

    /* 没有配置硬件滤波器，因此所有帧都属于"不匹配"，把它们全部放进 FIFO0 */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return 0U;
    }

    /* FDCAN1 的 NVIC 已由 Core/Src/fdcan.c 的 HAL_FDCAN_MspInit 使能（优先级 5），
     * 这里不再重复配置，避免两处设置不一致。 */

    if (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE
                                       | FDCAN_IT_BUS_OFF
                                       | FDCAN_IT_ERROR_PASSIVE
                                       | FDCAN_IT_ERROR_WARNING,
                                       0U) != HAL_OK)
    {
        return 0U;
    }

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        return 0U;
    }

    return 1U;
}

/*------------------------------------------------------------------------------
 * 发一帧并等它被回环收回来，返回 1 表示内容一致
 *----------------------------------------------------------------------------*/
static uint8_t bringup_run_once(void)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};
    uint32_t start_tick;
    uint8_t  index;
    uint8_t  same;

    for (index = 0U; index < BRINGUP_TX_DLC; index++)
    {
        last_tx_data[index] = (uint8_t)(tx_seq + index);
    }

    tx_header.Identifier          = BRINGUP_TX_STD_ID;
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    tx_header.DataLength          = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0U;

    rx_ready = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, last_tx_data) != HAL_OK)
    {
        tx_fail++;
        return 0U;
    }
    tx_ok++;

    start_tick = HAL_GetTick();
    while ((rx_ready == 0U) && ((HAL_GetTick() - start_tick) < BRINGUP_RX_TIMEOUT_MS))
    {
        /* 等接收中断 */
    }

    if (rx_ready == 0U)
    {
        rx_timeout++;
        return 0U;
    }

    rx_ok++;

    same = (uint8_t)((rx_id == BRINGUP_TX_STD_ID) && (rx_dlc == BRINGUP_TX_DLC)) ? 1U : 0U;
    for (index = 0U; index < BRINGUP_TX_DLC; index++)
    {
        if (rx_data[index] != last_tx_data[index])
        {
            same = 0U;
        }
    }

    if (same == 0U)
    {
        rx_mismatch++;
    }

    tx_seq++;
    return same;
}

/*------------------------------------------------------------------------------
 * 打印统计
 *----------------------------------------------------------------------------*/
static void bringup_report(void)
{
    bringup_log("tx=%lu rx=%lu mismatch=%lu timeout=%lu txerr=%lu err=%lu last_err=0x%lX fifo0=%lu free=%lu",
                (unsigned long)tx_ok,
                (unsigned long)rx_ok,
                (unsigned long)rx_mismatch,
                (unsigned long)rx_timeout,
                (unsigned long)tx_fail,
                (unsigned long)err_events,
                (unsigned long)last_error_status,
                (unsigned long)HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0),
                (unsigned long)HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1));
}

/*------------------------------------------------------------------------------
 * 主入口
 *----------------------------------------------------------------------------*/
int main(void)
{
    uint32_t round = 0U;

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART1_UART_Init();

    bringup_log("");
    bringup_log("[BR][CAN] FDCAN1 internal loopback bring-up");
    bringup_log("[BR][CAN] core=%luMHz hclk=%luMHz pclk1=%luMHz expect=%lu",
                (unsigned long)(SystemCoreClock / 1000000UL),
                (unsigned long)(HAL_RCC_GetHCLKFreq() / 1000000UL),
                (unsigned long)(HAL_RCC_GetPCLK1Freq() / 1000000UL),
                (unsigned long)BRINGUP_EXPECT_BAUD);

    if (bringup_can_init() == 0U)
    {
        bringup_log("[BR][CAN] FAIL init");
        Error_Handler();
    }
    bringup_log("[BR][CAN] init ok, loopback started");

    for (;;)
    {
        (void)bringup_run_once();
        round++;

        if ((round % BRINGUP_REPORT_EVERY) == 0U)
        {
            bringup_report();
        }

        HAL_Delay(1U);
    }
}

/*------------------------------------------------------------------------------
 * CubeMX 生成的 gpio.c / fdcan.c / usart.c 在初始化失败时会调用 Error_Handler()，
 * 正常由 Core/Src/main.c 提供；本固件不编译 main.c，所以在这里补一份。
 *----------------------------------------------------------------------------*/
void Error_Handler(void)
{
    __disable_irq();
    for (;;)
    {
    }
}

/* 说明：FDCAN1_IT0_IRQHandler() 现在由 Core/Src/stm32h7xx_it.c 提供，
 * 本文件不再重复定义，否则链接期会报 multiple definition。 */

/*------------------------------------------------------------------------------
 * 接收 FIFO0 回调：只把帧搬出来、置标志，比对交给主循环
 *----------------------------------------------------------------------------*/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t data[8];
    uint8_t index;

    if (hfdcan->Instance != FDCAN1)
    {
        return;
    }
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    {
        return;
    }
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, data) != HAL_OK)
    {
        return;
    }

    for (index = 0U; index < 8U; index++)
    {
        rx_data[index] = data[index];
    }
    rx_id  = rx_header.Identifier;
    rx_dlc = (rx_header.DataLength >> 16U);
    rx_ready = 1U;
}

/*------------------------------------------------------------------------------
 * 错误状态回调：总线关闭 / 错误被动 / 错误警告
 *----------------------------------------------------------------------------*/
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if (hfdcan->Instance != FDCAN1)
    {
        return;
    }

    err_events++;
    last_error_status = ErrorStatusITs;
}
