#ifndef __LED_H__
#define __LED_H__
#include "gpiopin.h"
typedef struct 
{
    GPIO_TypeDef *port;
    uint16_t pin;
}LED_struct;

void led_init(void);
void led_on(LED_struct *led);
void led_off(LED_struct *led);
void led_toggle(LED_struct *led);
void LED_task(int remote_state, int flight_state,uint8_t count);

extern LED_struct left_top_led;
extern LED_struct right_top_led;
extern LED_struct left_bottom_led;
extern LED_struct right_bottom_led;


#endif
