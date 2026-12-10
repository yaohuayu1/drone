#ifndef __DATADEAL_H__
#define __DATADEAL_H__
#include "sys.h"
#include "KEY.h"
#include "Joystick.h"
#define FRAME_HEAD_CHECK_1 'c'
#define FRAME_HEAD_CHECK_2 'l'
#define FRAME_HEAD_CHECK_3 'l'
typedef struct 
{
    int16_t thr;
    int16_t yaw;
    int16_t pit;
    int16_t rol;
    uint8_t shutdown;   // 1: 关闭  0: 不关机
    uint8_t fix_height; // 1. 切换定高和不定高 0: 不切换
} Remote_Struct;

void Key_data_deal(void);
void Joystick_data_deal(void);
void calibrate_joystick(void);
extern Remote_Struct romote;
#endif
