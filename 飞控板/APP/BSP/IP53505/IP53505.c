#include "IP53505.h"
#include "gpiopin.h"
void Int_IP53505_Start(void)
{

    gpio_init(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_MODE_OUTPUT_PP);
    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS( 100 ));
    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_SET);
}
void Int_IP5305T_shutdown(void)
{
    // 首次 10s 保活之前也允许关机。
    gpio_init(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_MODE_OUTPUT_PP);
    // 1s 中连续短按两次按钮
    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS( 100 ));
    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_SET);
    vTaskDelay(pdMS_TO_TICKS( 200 ));

    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS( 100 ));
    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_SET);
}

