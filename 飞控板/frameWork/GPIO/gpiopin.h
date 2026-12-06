#ifndef __GPIO_H__
#define __GPIO_H__

#include "sys.h"
#define POWER_KEY_Pin GPIO_PIN_2
#define POWER_KEY_GPIO_Port GPIOB


#define LED1_Pin GPIO_PIN_12
#define LED1_GPIO_Port GPIOA


#define LED2_Pin GPIO_PIN_11
#define LED2_GPIO_Port GPIOA


#define LED3_Pin GPIO_PIN_15
#define LED3_GPIO_Port GPIOB


#define LED4_Pin GPIO_PIN_14
#define LED4_GPIO_Port GPIOB
// GPIO function declarations and definitions go here
void gpio_init(GPIO_TypeDef *GPIOx,uint16_t pin, uint8_t mode);

#endif // __GPIO_H__
