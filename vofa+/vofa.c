#include "vofa.h"
#include "main.h"

#include <stdio.h>
#include <string.h>

static const uint8_t vofa_tail[4] = {0x00, 0x00, 0x80, 0x7F};       // JustFloat 帧尾
static Vofa_Mode_e vofa_mode = VOFA_MODE_JUSTFLOAT;

extern UART_HandleTypeDef huart1;

// USART1 115200，15 通道一帧 64 字节约 5.6 ms，20 ms 超时足够
static void Vofa_Write(const uint8_t *data, uint16_t length)
{
    (void)HAL_UART_Transmit(&huart1, data, length, 20);
}

static void Vofa_SendJustFloat(const float *channels, uint8_t count)
{
    uint8_t frame[16 * sizeof(float) + sizeof(vofa_tail)];

    memcpy(frame, channels, count * sizeof(float));
    memcpy(&frame[count * sizeof(float)], vofa_tail, sizeof(vofa_tail));

    Vofa_Write(frame, (uint16_t)(count * sizeof(float) + sizeof(vofa_tail)));
}

static void Vofa_SendFireWater(const float *channels, uint8_t count)
{
    char line[160];
    int length = 0;

    for (uint8_t i = 0; i < count; i++)
    {
        length += snprintf(&line[length], (size_t)(sizeof(line) - (size_t)length),
                           (i == 0) ? "%.4f" : ",%.4f", channels[i]);
    }

    line[length++] = '\n';
    Vofa_Write((const uint8_t *)line, (uint16_t)length);
}

void Vofa_Init(Vofa_Mode_e mode)
{
    vofa_mode = mode;
}

void Vofa_Send(const float *channels, uint8_t count)
{
    if ((channels == NULL) || (count == 0) || (count > 16))
    {
        return;
    }

    if (vofa_mode == VOFA_MODE_FIREWATER)
    {
        Vofa_SendFireWater(channels, count);
    }
    else
    {
        Vofa_SendJustFloat(channels, count);
    }
}
