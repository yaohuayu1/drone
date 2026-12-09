#include "datadeal.h"

Joystick_Struct joystick = {0};
Remote_Struct romote = {0};
// 区分一下摇杆的控制值和按键的微调值
int16_t key_pit_offset = 0;  // 往前飞是正
int16_t key_roll_offset = 0; // 往右飞是正

// 记录摇杆偏移量
int16_t thr_offset = 0;
int16_t yaw_offset = 0;
int16_t pit_offset = 0;
int16_t rol_offset = 0;
void Key_data_deal(void)
{
    Key_state state = Key_get_state();
    if(state == KEY_UP)
    {
        //俯仰角+
        key_pit_offset += 10;
    }
    else if(state == KEY_DOWN)
    {
        //俯仰角-
        key_pit_offset -= 10;
    }
    else if(state == KEY_LEFT)
    {
        //横滚角+
        key_roll_offset += 10;
    }
    else if(state == KEY_RIGHT)
    {
        //横滚角-
        key_roll_offset -= 10;
    }
    else if(state == KEY_LEFT_UP)
    {
        //关机状态
        romote.shutdown = 1;
    }
    else if(state == KEY_RIGHT_UP)
    {
        //定高状态
        romote.fix_height = 1;
    }
    else if(state == KEY_RIGHT_UP_LONG)
    {
        //矫准摇杆
        //TODO...
    }
}

