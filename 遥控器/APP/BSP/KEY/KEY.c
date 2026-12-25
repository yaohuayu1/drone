#include  "KEY.h"


void Key_init(void)
{
    gpio_init(KEY_UP_PORT,KEY_UP_PIN,GPIO_MODE_INPUT);
    gpio_init(KEY_RIGHT_PORT,KEY_RIGHT_PIN,GPIO_MODE_INPUT);
    gpio_init(KEY_LEFT_PORT,KEY_LEFT_PIN,GPIO_MODE_INPUT);
    gpio_init(KEY_DOWN_PORT,KEY_DOWN_PIN,GPIO_MODE_INPUT);
    gpio_init(KEY_LEFT_UP_PORT,KEY_LEFT_UP_PIN,GPIO_MODE_INPUT);
    gpio_init(KEY_RIGHT_UP_PORT,KEY_RIGHT_UP_PIN,GPIO_MODE_INPUT);
}

static volatile uint8_t suppress_top;

// 在发送任务直接扫描，优先于普通按键，持续发送直至放开后至少 250ms。
uint8_t Key_emergency(void)
{
    static TickType_t since, last;
    static uint8_t both, active;
    TickType_t now = xTaskGetTickCount();
    if (HAL_GPIO_ReadPin(KEY_LEFT_UP_PORT, KEY_LEFT_UP_PIN) == GPIO_PIN_RESET &&
        HAL_GPIO_ReadPin(KEY_RIGHT_UP_PORT, KEY_RIGHT_UP_PIN) == GPIO_PIN_RESET)
    {
        suppress_top = 1;
        if (!both) { both = 1; since = now; }
        if (now - since >= pdMS_TO_TICKS(60))
        {
            last = now;
            active = 1;
        }
    }
    else both = 0;
    if (active && now - last >= pdMS_TO_TICKS(250)) active = 0;
    return active;
}

// 每 20ms 采样，单键在释放时触发。组合键不能在松开时误发关机或定高。
Key_state Key_get_state(void)
{
    static Key_state down = KEY_NONE;
    static TickType_t since;
    TickType_t now = xTaskGetTickCount();
    Key_state key = KEY_NONE;
    uint8_t left = HAL_GPIO_ReadPin(KEY_LEFT_UP_PORT, KEY_LEFT_UP_PIN) == GPIO_PIN_RESET;
    uint8_t right = HAL_GPIO_ReadPin(KEY_RIGHT_UP_PORT, KEY_RIGHT_UP_PIN) == GPIO_PIN_RESET;
    if ((left && right) || suppress_top)
    {
        suppress_top = left || right;
        down = KEY_NONE;
        return KEY_NONE;
    }
    if (left) key = KEY_LEFT_UP;
    else if (right) key = KEY_RIGHT_UP;
    else if (!HAL_GPIO_ReadPin(KEY_UP_PORT, KEY_UP_PIN)) key = KEY_UP;
    else if (!HAL_GPIO_ReadPin(KEY_DOWN_PORT, KEY_DOWN_PIN)) key = KEY_DOWN;
    else if (!HAL_GPIO_ReadPin(KEY_LEFT_PORT, KEY_LEFT_PIN)) key = KEY_LEFT;
    else if (!HAL_GPIO_ReadPin(KEY_RIGHT_PORT, KEY_RIGHT_PIN)) key = KEY_RIGHT;
    if (key != KEY_NONE)
    {
        if (key != down) { down = key; since = now; }
        return KEY_NONE;
    }
    key = down;
    down = KEY_NONE;
    if (now - since < pdMS_TO_TICKS(15)) return KEY_NONE;
    if (key == KEY_RIGHT_UP && now - since > pdMS_TO_TICKS(1000))
        return KEY_RIGHT_UP_LONG;
    return key;
}
