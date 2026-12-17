#include "remote_revice.h"
#include "main.h"

extern UART_HandleTypeDef huart3;

#define CRSF_ADDRESS                     0xC8U                  //CRSF地址
#define CRSF_LEN_RC_CHANNELS             0x18U                  //RC通道数据长度
#define CRSF_TYPE_RC_CHANNELS_PACKED     0x16U                  //RC通道打包数据类型
#define CRSF_MAX_FRAME_SIZE              64U                    //最大帧大小

static uint8_t rx_byte;                                        //逐字节接收缓存
static uint8_t rc_rx_started;                                  //接收状态标志

static uint8_t crsf_frame[CRSF_MAX_FRAME_SIZE];                //组装完整CRSF帧的缓冲区
static uint8_t crsf_index;                                     //记录收到多少字节，下一个字节要写入的位置
static uint16_t crsf_expected_size;                            //记录预期的CRSF帧长度，收到长度字段后计算得到

volatile ELRS_t Elrs;

static void RC_Reset_Crsf_Parser(void)
{
    crsf_index = 0U;
    crsf_expected_size = 0U;
}

/*-----------------------------------------------------启动单字节中断接收，出错后重新挂载------------------------------------------------*/
static void RC_Start_RX(void)
{
    __HAL_UART_CLEAR_PEFLAG(&huart3);
    __HAL_UART_CLEAR_FEFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_IDLEFLAG(&huart3);

    if (HAL_UART_Receive_IT(&huart3, &rx_byte, 1U) == HAL_OK)
    {
        rc_rx_started = 1U;
    }
    else
    {
        rc_rx_started = 0U;
    }
}

/*------------------------------------------------------------------初始化----------------------------------------------------------------*/
void RC_Init(void)
{
    // 生成代码里的USART3波特率是旧 .ioc 的115200，先按420000重配一遍
    huart3.Init.BaudRate = 420000U;
    (void)HAL_UART_Init(&huart3);

    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    rc_rx_started = 0U;
    RC_Reset_Crsf_Parser();
}

void RC_Receive(void)
{
    if (rc_rx_started == 0U)
    {
        RC_Reset_Crsf_Parser();
        RC_Start_RX();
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
    int16_t channels[16] = {0};

    if ((data_buff[0] != CRSF_ADDRESS) || (data_buff[1] != CRSF_LEN_RC_CHANNELS) ||
        (data_buff[2] != CRSF_TYPE_RC_CHANNELS_PACKED))
    {
        return;
    }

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
    channels[12] = (int16_t)(((data_buff[19] >> 4) | (data_buff[20] << 4)) & 0x07FFU);
    channels[13] = (int16_t)(((data_buff[20] >> 7) | (data_buff[21] << 1) | (data_buff[22] << 9)) & 0x07FFU);
    channels[14] = (int16_t)(((data_buff[22] >> 2) | (data_buff[23] << 6)) & 0x07FFU);
    channels[15] = (int16_t)(((data_buff[23] >> 5) | (data_buff[24] << 3)) & 0x07FFU);

    channels[0] -= 960;
    channels[1] -= 992;
    channels[2] -= 992;
    channels[3] -= 992;
    channels[9] -= 992;
    channels[11] -= 992;

    RC_Gear_Change(&channels[5]);
    RC_Gear_Change(&channels[6]);
    RC_Gear_Change(&channels[7]);
    RC_Gear_Change(&channels[8]);

    RC_Dead_Zone(&channels[0]);
    RC_Dead_Zone(&channels[1]);
    RC_Dead_Zone(&channels[2]);
    RC_Dead_Zone(&channels[3]);

    RC_Key_Change(&channels[4]);
    RC_Key_Change(&channels[10]);

    for (uint8_t index = 0U; index < 16U; index++)
    {
        Elrs.ch[index] = channels[index];
    }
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

/*------------------------------------------------------------------串口中断----------------------------------------------------------------*/
void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart3);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    RC_Process_RxByte(rx_byte);

    if (HAL_UART_Receive_IT(huart, &rx_byte, 1U) != HAL_OK)
    {
        rc_rx_started = 0U;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    __HAL_UART_CLEAR_OREFLAG(huart);
    if (HAL_UART_Receive_IT(huart, &rx_byte, 1U) == HAL_OK)
    {
        rc_rx_started = 1U;
    }
    else
    {
        rc_rx_started = 0U;
    }
}
