#include "sys.h"
#include "uart1.h"
#include "LED.h"
#include "delay.h"
extern void creat_task_start(void);
extern void cslock_init(void);
int main(void)
{
    
    HAL_Init();
    HAL_SuspendTick();
    stm32_clock_init(RCC_PLL_MUL9);
    uart2_init(115200);
    cslock_init();
    MX_SPI1_Init();
    printf("%s\r\n",__func__);

//    while(1)
//    {
//        led1_toggle();
//        for(int i = 0;i<500000;i++);

//    }
    
    creat_task_start();
    vTaskStartScheduler();
}
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
// дк main.c Лђ usart.c жа
