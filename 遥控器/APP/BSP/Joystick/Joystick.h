#ifndef __JOYSTICK_H__
#define __JOYSTICK_H__


#include "sys.h"
#include "adc.h"
#include "dma.h"
typedef struct
{
    int16_t thr;
    int16_t yaw;
    int16_t pit;
    int16_t rol;
} Joystick_Struct;

void Joystick_init(void);
void Joystick_get(Joystick_Struct *joystick);
#endif
