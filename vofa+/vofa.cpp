#include "vofa.h"

#include "main.h"

#include <cfloat>
#include <cstdio>
#include <cstring>

extern "C"
{
extern UART_HandleTypeDef huart1;
}

namespace
{
constexpr uint8_t kFrameTail[4] = {0x00, 0x00, 0x80, 0x7F};       // JustFloat 帧尾
}

class VofaStream
{
public:
    static void setMode(Vofa_Mode_e value);
    static void send(const float *channels, uint8_t count);

private:
    static void write(const uint8_t *data, uint16_t length);
    static void sendJustFloat(const float *channels, uint8_t count);
    static void sendFireWater(const float *channels, uint8_t count);

    static Vofa_Mode_e mode;
};

Vofa_Mode_e VofaStream::mode = VOFA_MODE_JUSTFLOAT;

void VofaStream::setMode(Vofa_Mode_e value)
{
    mode = value;
}

// 二进制波形每帧含全部通道和帧尾。
void VofaStream::write(const uint8_t *data, uint16_t length)
{
    (void)HAL_UART_Transmit(&huart1, data, length, 20);
}

void VofaStream::send(const float *channels, uint8_t count)
{
    if ((channels == nullptr) || (count == 0) || (count > VOFA_CHANNELS))
    {
        return;
    }

    if (mode == VOFA_MODE_FIREWATER)
    {
        sendFireWater(channels, count);
    }
    else
    {
        sendJustFloat(channels, count);
    }
}

void VofaStream::sendJustFloat(const float *channels, uint8_t count)
{
    uint8_t frame[VOFA_CHANNELS * sizeof(float) + sizeof(kFrameTail)];

    std::memcpy(frame, channels, count * sizeof(float));
    std::memcpy(&frame[count * sizeof(float)], kFrameTail, sizeof(kFrameTail));

    write(frame, static_cast<uint16_t>(count * sizeof(float) + sizeof(kFrameTail)));
}

void VofaStream::sendFireWater(const float *channels, uint8_t count)
{
    // 逐个字段发送，给符号、最高位、小数点、四位小数、分隔符和结束符留空间。
    char field[FLT_MAX_10_EXP + 9];
    for (uint8_t i = 0; i < count; i++)
    {
        std::snprintf(field, sizeof(field), "%.4f%c", channels[i], i + 1 == count ? '\n' : ',');
        write(reinterpret_cast<const uint8_t *>(field), static_cast<uint16_t>(std::strlen(field)));
    }
}

extern "C" void Vofa_Init(Vofa_Mode_e mode)
{
    VofaStream::setMode(mode);
}

extern "C" void Vofa_Send(const float *channels, uint8_t count)
{
    VofaStream::send(channels, count);
}
