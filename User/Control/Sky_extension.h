#ifndef SKY_EXTENSION_H
#define SKY_EXTENSION_H
#include <stdbool.h>

typedef enum
{
    SKY_EXT_WAITING, SKY_EXT_SEEKING, SKY_EXT_RETRACTING = 3, SKY_EXT_HOLDING,
    SKY_EXT_STOPPED
} Sky_Extension_State_t;

void Sky_Extension_Init(void);
Sky_Extension_State_t Sky_Extension_Update(bool cancel);
#endif
