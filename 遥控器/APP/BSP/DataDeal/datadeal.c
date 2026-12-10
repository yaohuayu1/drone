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

void calibrate_joystick(void)
{
        // 零偏校准的逻辑就是减去零偏的值
    // 首先清空掉按键的微调值
    key_pit_offset = 0;
    key_roll_offset = 0;
    // 多次读取求平均值
    int16_t thr_sum = 0;
    int16_t yaw_sum = 0;
    int16_t pit_sum = 0;
    int16_t rol_sum = 0;
    for (uint8_t i = 0; i < 10; i++)
    {
        Joystick_data_deal();
        thr_sum += joystick.thr - 0;
        yaw_sum += joystick.yaw - 500;
        pit_sum += joystick.pit - 500;
        rol_sum += joystick.rol - 500;
        vTaskDelay(10);
    }

    // 零偏校准的偏移值没有累加的效果  会造成两次校准退回的情况
    thr_offset += thr_sum / 10;
    yaw_offset += yaw_sum / 10;
    pit_offset += pit_sum / 10;
    rol_offset += rol_sum / 10;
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
        calibrate_joystick();
    }
}

void Joystick_data_deal(void)
{
    taskENTER_CRITICAL();
    Joystick_get(&joystick);

    // 理论上  摇杆的任务运行到这一行  有可能跳转到按键任务的 => 会出现按键任务使用的摇杆数据没有经过处理
    // 2. 处理范围和极性  想要使用的范围值0-1000 => ADC的范围是0-4095
    joystick.thr = 1000-(joystick.thr * 1000 / 4095);
    joystick.yaw = 1000-(joystick.yaw * 1000 / 4095);
    joystick.pit = 1000-(joystick.pit * 1000 / 4095);
    joystick.rol = 1000-(joystick.rol * 1000 / 4095);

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

    taskEXIT_CRITICAL();

    romote.thr = joystick.thr;
    romote.yaw = joystick.yaw;
    romote.pit = joystick.pit;
    romote.rol = joystick.rol;
    // myprintf(":%d,%d,%d,%d\n", joystick.thr, joystick.yaw, joystick.pit, joystick.rol);
    
}

