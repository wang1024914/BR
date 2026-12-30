#ifndef VOFA_H
#define VOFA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

// VOFA+ 数据协议：JustFloat 为二进制帧，FireWater 为逗号分隔文本
typedef enum
{
    VOFA_MODE_JUSTFLOAT = 0,
    VOFA_MODE_FIREWATER
} Vofa_Mode_e;

// 选择协议，默认 JustFloat；重新初始化会清掉模式
void Vofa_Init(Vofa_Mode_e mode);

// 波形任务与发送缓冲共用通道数。
enum { VOFA_CHANNELS = 25 };
void Vofa_Send(const float *channels, uint8_t count);

#ifdef __cplusplus
}
#endif

#endif
