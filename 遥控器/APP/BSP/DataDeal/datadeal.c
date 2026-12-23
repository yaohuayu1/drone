#include "datadeal.h"

Joystick_Struct joystick = {0};
Remote_Struct romote = {.thr = 0, .yaw = 500, .pit = 500, .rol = 500};
// 区分一下摇杆的控制值和按键的微调值
int16_t key_pit_offset = 0;  // 往前飞是正
int16_t key_roll_offset = 0; // 往右飞是正

// 记录摇杆偏移量
int16_t thr_offset = 0;
int16_t yaw_offset = 0;
int16_t pit_offset = 0;
int16_t rol_offset = 0;

int16_t Com_init(int16_t value,int16_t min,int16_t max)
{
    int16_t result = value;
    if(value>max)
    {
        result = max;
    }
    else if(value<min)
    {
        result = min;
    }
    return result;
}

// 校准直接使用原始读数，避免上一次零偏及限幅进入本次平均值。
static void read_sticks(Joystick_Struct *stick)
{
    Joystick_get(stick);
    stick->thr = 1000 - stick->thr * 1000 / 4095;
    stick->yaw = 1000 - stick->yaw * 1000 / 4095;
    stick->pit = 1000 - stick->pit * 1000 / 4095;
    stick->rol = 1000 - stick->rol * 1000 / 4095;
}

void calibrate_joystick(void)
{
    Joystick_Struct raw;
    int32_t thr = 0, yaw = 0, pit = 0, rol = 0;
    for (unsigned i = 0; i < 10; ++i)
    {
        read_sticks(&raw);
        // 高油门误长按时不要重设零点或清空已有微调。
        if (raw.thr > 100) return;
        thr += raw.thr;
        yaw += raw.yaw - 500;
        pit += raw.pit - 500;
        rol += raw.rol - 500;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    taskENTER_CRITICAL();
    key_pit_offset = key_roll_offset = 0;
    thr_offset = thr / 10;
    yaw_offset = yaw / 10;
    pit_offset = pit / 10;
    rol_offset = rol / 10;
    taskEXIT_CRITICAL();
}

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
        // 向左微调，横滚目标减小
        key_roll_offset -= 10;
    }
    else if(state == KEY_RIGHT)
    {
        // 向右微调，横滚目标增大
        key_roll_offset += 10;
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
        calibrate_joystick();
    }
}

void Joystick_data_deal(void)
{
    taskENTER_CRITICAL();
    read_sticks(&joystick);
    // 3. 处理零偏校准
    joystick.thr -= thr_offset;
    joystick.yaw -= yaw_offset;
    joystick.pit -= pit_offset;
    joystick.rol -= rol_offset;
    //按键的微调值
    joystick.pit += key_pit_offset;
    joystick.rol += key_roll_offset;

    joystick.thr = Com_init(joystick.thr, 0, 1000);
    joystick.yaw = Com_init(joystick.yaw, 0, 1000);
    joystick.pit = Com_init(joystick.pit, 0, 1000);
    joystick.rol = Com_init(joystick.rol, 0, 1000);


    romote.thr = joystick.thr;
    romote.yaw = joystick.yaw;
    romote.pit = joystick.pit;
    romote.rol = joystick.rol;
    taskEXIT_CRITICAL();
    // myprintf(":%d,%d,%d,%d\n", joystick.thr, joystick.yaw, joystick.pit, joystick.rol);
    
}

