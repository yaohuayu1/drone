#include "LED.h"

LED_struct left_top_led = {LED1_GPIO_Port, LED1_Pin};
LED_struct right_top_led = {LED2_GPIO_Port, LED2_Pin};
LED_struct left_bottom_led = {LED3_GPIO_Port, LED3_Pin};
LED_struct right_bottom_led = {LED4_GPIO_Port, LED4_Pin};

void led_init(void)
{
    gpio_init(LED1_GPIO_Port, LED1_Pin, GPIO_MODE_OUTPUT_PP);
    gpio_init(LED2_GPIO_Port, LED2_Pin, GPIO_MODE_OUTPUT_PP);
    gpio_init(LED3_GPIO_Port, LED3_Pin, GPIO_MODE_OUTPUT_PP);
    gpio_init(LED4_GPIO_Port, LED4_Pin, GPIO_MODE_OUTPUT_PP);
}



void led_on(LED_struct *led)
{
    HAL_GPIO_WritePin(led->port, led->pin, GPIO_PIN_RESET);
}
void led_off(LED_struct *led)
{
    HAL_GPIO_WritePin(led->port, led->pin, GPIO_PIN_SET);
}
void led_toggle(LED_struct *led)
{
    HAL_GPIO_TogglePin(led->port, led->pin);
}

void LED_task(int remote_state, int flight_state)
{
    static uint8_t count = 0;
    static uint8_t sleep_count = 0;
    if (standby_state == FC_SLEEP)
    {
        // 每 3 秒闪一次左后灯，避免误认为已关机。
        led_off(&left_top_led);
        led_off(&right_top_led);
        led_off(&right_bottom_led);
        if (sleep_count == 0) led_on(&left_bottom_led);
        else led_off(&left_bottom_led);
        if (++sleep_count == 30) sleep_count = 0;
        count = 0;
        return;
    }
    sleep_count = 0;
    if (standby_state == FC_WAKING || standby_state == FC_WAIT_LOW)
    {
        led_off(&left_top_led);
        led_off(&right_top_led);
        if (count == 0) { led_on(&left_bottom_led); led_on(&right_bottom_led); }
        else { led_off(&left_bottom_led); led_off(&right_bottom_led); }
        count = (count == 0);
        return;
    }
    // 前两个灯表示连接状态
    // 1. 判断当前连接状态
    if(remote_state == REMOTE_CONNECTED)
    {
        // 点亮前两个灯
        led_on(&left_top_led);
        led_on(&right_top_led);
    }
    else
    {
        //关闭前两个灯
        led_off(&left_top_led);
        led_off(&right_top_led);
    }
            // 后两个灯表示飞行状态
        // 2. 判断当前飞行状态
    if(flight_state == IDLE)
    {
        // 灯慢闪烁 => 500ms亮 500ms灭
        if(count %5 == 0)
        {
            led_toggle(&left_bottom_led);
            led_toggle(&right_bottom_led);
        }

    }
    else if(flight_state == NORMAL)
    {
        // 灯快闪烁 => 200ms亮 200ms灭
        if(count %2 == 0)
        {
            led_toggle(&left_bottom_led);
            led_toggle(&right_bottom_led);
        }
    }
    else if(flight_state == FIX_HEIGHT)
    {
        // 灯常亮
        led_on(&left_bottom_led);
        led_on(&right_bottom_led);
    }
    else if(flight_state == FAIL)
    {
        // 灯灭
        led_off(&left_bottom_led);
        led_off(&right_bottom_led);
    }
    // 任务每100ms调用一次，count每调用一次自增，计满10(1s)归零
    // 注意：静态变量必须在这里自增，否则count恒为0，
    // IDLE(count%5==0) 和 NORMAL(count%2==0) 都会退化成每100ms翻转一次
    count++;
    // 将count计数重置
    if (count >= 10)
    {
        count = 0;
    }
}
