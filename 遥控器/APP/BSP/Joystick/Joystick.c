#include "Joystick.h"

static volatile uint16_t adc_buff[4] = {0};

void Joystick_init(void)
{
     __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV6);
    DMA_Init();
    ADC1_Init();
    // 直接使用HAL中的函数  开启ADC
    // 16位数据的地址值  其实是32位   32位数据的地址值也是32位
    // 32单片机 使用的ADC转换为12位精度  范围 0-4095
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buff,4);
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT);   // 只搬数据，不打扰 CPU
}

void Joystick_get(Joystick_Struct* joystick)
{
    joystick->thr = adc_buff[0];
    joystick->yaw = adc_buff[1];
    joystick->pit = adc_buff[2];
    joystick->rol = adc_buff[3];
}
