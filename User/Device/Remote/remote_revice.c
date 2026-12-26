#include "remote_revice.h"
#include "Gripper_config.h"

#define RC_RX_BUF_SIZE                   64U                    //64字节大小缓冲区接收CRSF数据流

#define CRSF_ADDRESS                     0xC8U                  //CRSF地址
#define CRSF_LEN_RC_CHANNELS             0x18U                  //RC通道数据长度
#define CRSF_TYPE_RC_CHANNELS_PACKED     0x16U                  //RC通道打包数据类型
#define CRSF_RC_FRAME_SIZE               26U                    //RC帧大小，长度字段值24+地址1字节+长度字段1字节=26字节
#define CRSF_MAX_FRAME_SIZE              64U                    //最大帧大小
#define CRSF_CRC_POLY                    0xD5U                  //CRC多项式

static uint8_t rx_buff[RC_RX_BUF_SIZE];                         //DMA原始接收缓冲区
static uint16_t rx_dma_position;                                //记录处理到的DMA缓冲区位置
static volatile uint8_t rc_rx_started;                                   //接收状态标志

static uint8_t crsf_frame[CRSF_MAX_FRAME_SIZE];                 //组装完整CRSF帧的缓冲区
static uint8_t crsf_index;                                      //记录收到多少字节，下一个字节要写入的位置，达到预期长度后进行解码
static uint16_t crsf_expected_size;                             //记录预期的CRSF帧长度，收到长度字段后计算得到

volatile ELRS_t Elrs;
volatile uint8_t Elrs_CPressed;
volatile uint32_t Elrs_FrameCount;
volatile uint32_t Elrs_LastFrameMs;

/*-----------------------------------------------------启动接收DMA，UART出错后重新挂载DMA------------------------------------------------*/
static void RC_Start_DMA(void)
{
    __HAL_UART_CLEAR_PEFLAG(&huart7);
    __HAL_UART_CLEAR_FEFLAG(&huart7);
    __HAL_UART_CLEAR_NEFLAG(&huart7);
    __HAL_UART_CLEAR_OREFLAG(&huart7);
    __HAL_UART_CLEAR_IDLEFLAG(&huart7);

    rx_dma_position = 0U;
    
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart7, rx_buff, sizeof(rx_buff)) == HAL_OK)
    {
        /* 保留半传输事件，连续数据即使没有 IDLE 也能分段处理。 */
        rc_rx_started = 1U;
    }
    else
    {
        rc_rx_started = 0U;
    }
}

static void RC_Reset_Crsf_Parser(void)
{
    crsf_index = 0U;
    crsf_expected_size = 0U;
}

void RC_Receive(void)
{
    if (rc_rx_started == 0U)
    {
        RC_Reset_Crsf_Parser();
        RC_Start_DMA();
    }
}
/*---------------------------------------------------------------处理摇杆、拨档、按键值----------------------------------------------------*/
static void RC_Gear_Change(int16_t *value)
{
    if (*value < 594)
    {
        *value = 1;
    }
    else if (*value < 1395)
    {
        *value = 2;
    }
    else
    {
        *value = 3;
    }
}

static void RC_Key_Change(int16_t *value)
{
    *value = (*value > 992) ? 1 : 0;
}

static void RC_Dead_Zone(int16_t *value)
{
    if ((*value >= -5) && (*value <= 5))
    {
        *value = 0;
    }
}
/*-----------------------------------------------------------------------解析RC帧--------------------------------------------------------*/
static void RC_Frame_Analysis(const uint8_t *data_buff)
{
    int16_t channels[16];

    if ((data_buff[0] != CRSF_ADDRESS)|| (data_buff[1] != CRSF_LEN_RC_CHANNELS)|| (data_buff[2] != CRSF_TYPE_RC_CHANNELS_PACKED))
    {
        return;
    }

    uint8_t crc = 0U;
    for (unsigned i = 2; i < CRSF_RC_FRAME_SIZE - 1U; ++i)
    {
        crc ^= data_buff[i];
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80U) ? CRSF_CRC_POLY : 0U));
        }
    }
    if (crc != data_buff[CRSF_RC_FRAME_SIZE - 1U]) { return; }

    channels[0] = (int16_t)(((data_buff[3] >> 0) | (data_buff[4] << 8)) & 0x07FFU);
    channels[1] = (int16_t)(((data_buff[4] >> 3) | (data_buff[5] << 5)) & 0x07FFU);
    channels[2] = (int16_t)(((data_buff[5] >> 6) | (data_buff[6] << 2) | (data_buff[7] << 10)) & 0x07FFU);
    channels[3] = (int16_t)(((data_buff[7] >> 1) | (data_buff[8] << 7)) & 0x07FFU);
    channels[4] = (int16_t)(((data_buff[8] >> 4) | (data_buff[9] << 4)) & 0x07FFU);
    channels[5] = (int16_t)(((data_buff[9] >> 7) | (data_buff[10] << 1) | (data_buff[11] << 9)) & 0x07FFU);
    channels[6] = (int16_t)(((data_buff[11] >> 2) | (data_buff[12] << 6)) & 0x07FFU);
    channels[7] = (int16_t)(((data_buff[12] >> 5) | (data_buff[13] << 3)) & 0x07FFU);
    channels[8] = (int16_t)(((data_buff[14] >> 0) | (data_buff[15] << 8)) & 0x07FFU);
    channels[9] = (int16_t)(((data_buff[15] >> 3) | (data_buff[16] << 5)) & 0x07FFU);
    channels[10] = (int16_t)(((data_buff[16] >> 6) | (data_buff[17] << 2) | (data_buff[18] << 10)) & 0x07FFU);
    channels[11] = (int16_t)(((data_buff[18] >> 1) | (data_buff[19] << 7)) & 0x07FFU);

    channels[0] -= 960;
    channels[1] -= 992;
    channels[2] -= 992;
    channels[3] -= 992;
    channels[9] -= 992;
    channels[11] -= 992;

    /* 通道 9（ch[8]）是自复位按键：CRSF 原始 172/1811 归一化到 -100/+100。
     * 不能走 RC_Gear_Change，否则会变成 1/2/3，丢掉“按下→松开”的边沿。 */
    channels[8] = (int16_t)(((int32_t)channels[8] - 992) * 100 / 820);

    RC_Gear_Change(&channels[5]);
    RC_Gear_Change(&channels[6]);
    RC_Gear_Change(&channels[7]);

    RC_Dead_Zone(&channels[0]);
    RC_Dead_Zone(&channels[1]);
    RC_Dead_Zone(&channels[2]);
    RC_Dead_Zone(&channels[3]);

    RC_Key_Change(&channels[4]);
    RC_Key_Change(&channels[10]);

    /* 同一批 DMA 数据里按下后又松开，也保留一次按下事件。 */
    if (channels[5] != Elrs.E || channels[6] != Elrs.F) { Elrs_CPressed = 0U; }
    if (channels[8] > SKY_RC_ACTION_PRESSED_THRESHOLD && Elrs.C <= SKY_RC_ACTION_PRESSED_THRESHOLD)
    {
        Elrs_CPressed = 1U;
    }

    /* 本工程只解析前 12 个通道，ch[12..15] 预留并清零，
     * 否则上层会读到栈上的随机值。 */
    for (uint8_t index = 0U; index < 12U; index++)
    {
        Elrs.ch[index] = channels[index];
    }

    for (uint8_t index = 12U; index < 16U; index++)
    {
        Elrs.ch[index] = 0;
    }

    Elrs_FrameCount++;
    Elrs_LastFrameMs = HAL_GetTick();
}

/*---------------------------------------------------按字节寻找帧头、读取长度并组装完整 CRSF 帧---------------------------------------------*/
static void RC_Process_RxByte(uint8_t byte)
{
    if (crsf_index == 0U)
    {
        if (byte == CRSF_ADDRESS)
        {
            crsf_frame[crsf_index++] = byte;
        }
        return;
    }
    
    crsf_frame[crsf_index++] = byte;

    if (crsf_index == 2U)
    {
        crsf_expected_size = (uint16_t)byte + 2U;
        if ((byte < 2U) || (crsf_expected_size > CRSF_MAX_FRAME_SIZE))
        {
            RC_Reset_Crsf_Parser();
        }
        return;
    }

    if (crsf_index >= crsf_expected_size)
    {
        RC_Frame_Analysis(crsf_frame);
        RC_Reset_Crsf_Parser();
    }
}

static void RC_Process_RxBuffer(const uint8_t *data, uint16_t len)
{
    for (uint16_t index = 0U; index < len; index++)
    {
        RC_Process_RxByte(data[index]);
    }
}
/*------------------------------------------------------------------中断处理----------------------------------------------------------------*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance != UART7 || size > RC_RX_BUF_SIZE || size == rx_dma_position) { return; }

    /* TC 和 IDLE 可能同时报告 64。保留末尾位置，直到真实回绕。 */
    if (size < rx_dma_position)
    {
        RC_Process_RxBuffer(rx_buff + rx_dma_position, RC_RX_BUF_SIZE - rx_dma_position);
        rx_dma_position = 0U;
    }
    RC_Process_RxBuffer(rx_buff + rx_dma_position, size - rx_dma_position);
    rx_dma_position = size;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART7)
    {
        rc_rx_started = 0U;
    }
}
