#ifndef __GPIO_H__
#define __GPIO_H__

#include "sys.h"
#define POWER_KEY_Pin GPIO_PIN_15
#define POWER_KEY_GPIO_Port GPIOB
// GPIO function declarations and definitions go here
void IP53505_gpio_init(uint16_t pin, uint8_t mode);
void gpio_init(GPIO_TypeDef *GPIOx,uint16_t pin, uint8_t mode);
#endif // __GPIO_H__
