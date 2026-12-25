#ifndef __KEY_H__
#define __KEY_H__

#include "sys.h"
#include "gpiopin.h"

typedef enum
{
    KEY_NONE,
    KEY_UP,
    KEY_DOWN,
    KEY_LEFT,
    KEY_RIGHT,
    KEY_LEFT_UP,
    KEY_RIGHT_UP,
    KEY_RIGHT_UP_LONG,
} Key_state;


void Key_init(void);
Key_state Key_get_state(void);
uint8_t Key_emergency(void);
void Key_test(Key_state state);
#endif

