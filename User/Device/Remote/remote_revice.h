#ifndef REMOTE_REVICE_H
#define REMOTE_REVICE_H

#include <stdint.h>
#include <string.h>
#include "usart.h"

typedef union
{
    int16_t ch[16];

    struct
    {
        int16_t right_x;      /* ch[0]  右摇杆 X */
        int16_t right_y;      /* ch[1]  右摇杆 Y */
        int16_t left_y;       /* ch[2]  左摇杆 Y */
        int16_t left_x;       /* ch[3]  左摇杆 X */
        int16_t A;            /* ch[4]  开关 A */
        int16_t E;            /* ch[5]  开关 E */
        int16_t F;            /* ch[6]  开关 F */
        int16_t B;            /* ch[7]  开关 B */
        int16_t C;            /* ch[8]  通道9，自复位按键，松开 0、按下 1 */
        int16_t S2;           /* ch[9]  旋钮 S2 */
        int16_t D;            /* ch[10] 开关 D */
        int16_t S1;           /* ch[11] 旋钮 S1 */
        int16_t reserve_12;   /* ch[12] 暂未定义 */
        int16_t reserve_13;   /* ch[13] 暂未定义 */
        int16_t reserve_14;   /* ch[14] 暂未定义 */
        int16_t reserve_15;   /* ch[15] 暂未定义 */
    };
} ELRS_t;


void RC_Receive(void);

extern volatile ELRS_t Elrs;
extern volatile uint8_t Elrs_CPressed;  // 通道 9 上升沿，控制任务取走后清零

/* 帧计数与最后一帧时间戳，供控制层做首帧基准/失联判断。
 * 中断里每次成功解析一帧就自增/刷新，任务侧只读。 */
extern volatile uint32_t Elrs_FrameCount;
extern volatile uint32_t Elrs_LastFrameMs;

#endif
