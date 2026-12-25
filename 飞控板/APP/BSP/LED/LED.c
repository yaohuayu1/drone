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
    if ((flight_state == NORMAL || flight_state == FIX_HEIGHT) && vertical.phase == V_LAND)
    {
        // 测距闭环缓降时两灯同时三闪。
        if (count % 10 == 0 || count % 10 == 2 || count % 10 == 4)
        { led_on(&left_bottom_led); led_on(&right_bottom_led); }
        else { led_off(&left_bottom_led); led_off(&right_bottom_led); }
    }
    else if (flight_state == NORMAL && (vertical.phase == V_RETURN || vertical.phase == V_FLARE))
    {
        // 退出交接或近地收油时两灯同时双闪。
        if (count % 10 == 0 || count % 10 == 2)
        { led_on(&left_bottom_led); led_on(&right_bottom_led); }
        else { led_off(&left_bottom_led); led_off(&right_bottom_led); }
    }
    else if (flight_state == IDLE || flight_state == NORMAL)
    {
        // 主动同步两灯，从交替闪烁退出时不会留下反相状态。
        if (flight_state == IDLE ? (count % 10 < 5) : (count % 4 < 2))
        { led_on(&left_bottom_led); led_on(&right_bottom_led); }
        else { led_off(&left_bottom_led); led_off(&right_bottom_led); }
    }
    else if(flight_state == FIX_HEIGHT)
    {
        // 等待稳定悬停时交替闪烁；仅在辅助已接管后一起常亮。
        if (vertical.phase == V_HOLD)
        { led_on(&left_bottom_led); led_on(&right_bottom_led); }
        else if (count % 10 < 5)
        { led_on(&left_bottom_led); led_off(&right_bottom_led); }
        else { led_off(&left_bottom_led); led_on(&right_bottom_led); }
    }
    else if(flight_state == FAIL)
    {
        // 灯灭
        led_off(&left_bottom_led);
        led_off(&right_bottom_led);
    }
    if (++count >= 20) count = 0;
}
