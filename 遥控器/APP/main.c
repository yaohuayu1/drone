#include "sys.h"
#include "uart1.h"
#include "LED.h"
#include "delay.h"
extern void creat_task_start(void);
extern void cslock_init(void);
int main(void)
{
    cslock_init();
    HAL_Init();
    HAL_SuspendTick();
    stm32_clock_init(RCC_PLL_MUL9);
    uart1_init(115200);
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

// дк main.c Лђ usart.c жа
