#ifndef __GPIO_H__
#define __GPIO_H__

#include "sys.h"
#define POWER_KEY_Pin GPIO_PIN_15
#define POWER_KEY_GPIO_Port GPIOB


#define KEY_LEFT_UP_PORT   GPIOB
#define KEY_LEFT_UP_PIN    GPIO_PIN_2
#define KEY_RIGHT_UP_PORT  GPIOB
#define KEY_RIGHT_UP_PIN   GPIO_PIN_10
#define KEY_UP_PORT        GPIOB
#define KEY_UP_PIN         GPIO_PIN_11
#define KEY_RIGHT_PORT     GPIOB
#define KEY_RIGHT_PIN      GPIO_PIN_12
#define KEY_LEFT_PORT      GPIOB
#define KEY_LEFT_PIN       GPIO_PIN_13
#define KEY_DOWN_PORT      GPIOB
#define KEY_DOWN_PIN       GPIO_PIN_14



// GPIO function declarations and definitions go here
void gpio_init(GPIO_TypeDef *GPIOx,uint16_t pin, uint8_t mode);
#endif // __GPIO_H__
