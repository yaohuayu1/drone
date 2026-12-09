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

Key_state Key_get_state(void)
{
    if (HAL_GPIO_ReadPin(KEY_UP_PORT, KEY_UP_PIN) == GPIO_PIN_RESET)
    {
        // 1. 电弧抖动 => 需要进行消抖
        vTaskDelay(5);
        if (HAL_GPIO_ReadPin(KEY_UP_PORT, KEY_UP_PIN) == GPIO_PIN_RESET)
        {
            // 2. 人按下的时间通常比较长  =>  为了不被多次判断 => 等待抬起按键才返回
            while (HAL_GPIO_ReadPin(KEY_UP_PORT, KEY_UP_PIN) == GPIO_PIN_RESET)
            {
                vTaskDelay(1);
            }

            // KEY_UP被按下
            return KEY_UP;
        }
    }
    else if (HAL_GPIO_ReadPin(KEY_DOWN_PORT, KEY_DOWN_PIN) == GPIO_PIN_RESET)
    {
        // 1. 电弧抖动 => 需要进行消抖
        vTaskDelay(5);
        if (HAL_GPIO_ReadPin(KEY_DOWN_PORT, KEY_DOWN_PIN) == GPIO_PIN_RESET)
        {
            // 2. 人按下的时间通常比较长  =>  为了不被多次判断 => 等待抬起按键才返回
            while (HAL_GPIO_ReadPin(KEY_DOWN_PORT, KEY_DOWN_PIN) == GPIO_PIN_RESET)
            {
                vTaskDelay(1);
            }

            // KEY_UP被按下
            return KEY_DOWN;
        }
    }
    else if (HAL_GPIO_ReadPin(KEY_LEFT_PORT, KEY_LEFT_PIN) == GPIO_PIN_RESET)
    {
        // 1. 电弧抖动 => 需要进行消抖
        vTaskDelay(5);
        if (HAL_GPIO_ReadPin(KEY_LEFT_PORT, KEY_LEFT_PIN) == GPIO_PIN_RESET)
        {
            // 2. 人按下的时间通常比较长  =>  为了不被多次判断 => 等待抬起按键才返回
            while (HAL_GPIO_ReadPin(KEY_LEFT_PORT, KEY_LEFT_PIN) == GPIO_PIN_RESET)
            {
                vTaskDelay(1);
            }

            // KEY_UP被按下
            return KEY_LEFT;
        }
    }
    else if (HAL_GPIO_ReadPin(KEY_RIGHT_PORT, KEY_RIGHT_PIN) == GPIO_PIN_RESET)
    {
        // 1. 电弧抖动 => 需要进行消抖
        vTaskDelay(5);
        if (HAL_GPIO_ReadPin(KEY_RIGHT_PORT, KEY_RIGHT_PIN) == GPIO_PIN_RESET)
        {
            // 2. 人按下的时间通常比较长  =>  为了不被多次判断 => 等待抬起按键才返回
            while (HAL_GPIO_ReadPin(KEY_RIGHT_PORT, KEY_RIGHT_PIN) == GPIO_PIN_RESET)
            {
                vTaskDelay(1);
            }

            // KEY_UP被按下
            return KEY_RIGHT;
        }
    }
    else if (HAL_GPIO_ReadPin(KEY_LEFT_UP_PORT, KEY_LEFT_UP_PIN) == GPIO_PIN_RESET)
    {
        // 1. 电弧抖动 => 需要进行消抖
        vTaskDelay(5);
        if (HAL_GPIO_ReadPin(KEY_LEFT_UP_PORT, KEY_LEFT_UP_PIN) == GPIO_PIN_RESET)
        {
            // 2. 人按下的时间通常比较长  =>  为了不被多次判断 => 等待抬起按键才返回
            while (HAL_GPIO_ReadPin(KEY_LEFT_UP_PORT, KEY_LEFT_UP_PIN) == GPIO_PIN_RESET)
            {
                vTaskDelay(1);
            }

            // KEY_UP被按下
            return KEY_LEFT_UP;
        }
    }
    else if (HAL_GPIO_ReadPin(KEY_RIGHT_UP_PORT, KEY_RIGHT_UP_PIN) == GPIO_PIN_RESET)
    {
        TickType_t count1 = xTaskGetTickCount();
        // 1. 电弧抖动 => 需要进行消抖
        vTaskDelay(5);
        if (HAL_GPIO_ReadPin(KEY_RIGHT_UP_PORT, KEY_RIGHT_UP_PIN) == GPIO_PIN_RESET)
        {
            // 2. 人按下的时间通常比较长  =>  为了不被多次判断 => 等待抬起按键才返回
            while (HAL_GPIO_ReadPin(KEY_RIGHT_UP_PORT, KEY_RIGHT_UP_PIN) == GPIO_PIN_RESET)
            {
                vTaskDelay(1);
            }

            TickType_t count2 = xTaskGetTickCount();
            if(count2 - count1 > 1000)
            {
                return KEY_RIGHT_UP_LONG;
            }
            else
            {
                return KEY_RIGHT_UP;
            }
             
        }
    }
    return KEY_NONE;
}
