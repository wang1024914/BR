#ifndef REMOTE_REVICE_H
#define REMOTE_REVICE_H

#include <stdint.h>
#include <string.h>
#include "usart.h"

/* 遥控监视器的百分比。B/C 三档，D 为自锁停止键，E 为瞬时确认键。 */
enum { RC_LOW = -100, RC_MIDDLE = 0, RC_HIGH = 100 };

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
        int16_t B;            /* ch[5]  CH6 三档拨杆 B，下/中/上 = -100/0/+100 */
        int16_t C;            /* ch[6]  CH7 三档拨杆 C，下/中/上 = -100/0/+100 */
        int16_t D;            /* ch[7]  CH8 自锁键 D，停止 +100 / 解除 -100 */
        int16_t E;            /* ch[8]  CH9 瞬时键 E，按下 +100 / 松开 -100 */
        int16_t S2;           /* ch[9]  旋钮 S2 */
        int16_t reserve_10;   /* ch[10] CH11 暂未分配，保留原始值 */
        int16_t S1;           /* ch[11] 旋钮 S1 */
        int16_t reserve_12;   /* ch[12] 暂未定义 */
        int16_t reserve_13;   /* ch[13] 暂未定义 */
        int16_t reserve_14;   /* ch[14] 暂未定义 */
        int16_t reserve_15;   /* ch[15] 暂未定义 */
    };
} ELRS_t;


void RC_Receive(void);
/* 同一次中断快照，失联返回 0。session 在重连后改变，禁止沿用上一次按键。 */
uint8_t RC_Read(ELRS_t *rc, uint32_t *session);

extern volatile ELRS_t Elrs;

#endif
