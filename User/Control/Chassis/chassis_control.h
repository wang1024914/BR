#ifndef _CHASSIS_CONTROL_H
#define _CHASSIS_CONTROL_H

#define PI 3.1415926f

#include <stdint.h>
void Chassis_Control_Update(int16_t wheels[4]);
void Chassis_AutoDrive(float vx_mm_s);
void Chassis_AutoRelease(void);

#endif
