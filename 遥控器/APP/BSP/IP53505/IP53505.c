#include "IP53505.h"
#include "gpio.h"
void Int_IP53505_Start(void)
{

    IP53505_gpio_init(POWER_KEY_Pin, GPIO_MODE_OUTPUT_PP);
    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS( 100 ));
    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_SET);
}
