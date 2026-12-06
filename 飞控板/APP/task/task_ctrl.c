#include "taskall.h"
void task_ctrl_entry(void* arg)
{

    myprintf("%s\r\n",__FUNCTION__);
    TIM_Init();
    while(1)
    {
        motor_set_speed(&left_top_motor, 500);
        motor_start(&left_top_motor);
        vTaskDelay(pdMS_TO_TICKS( 5 ));
    }
}
static TaskHandle_t TaskHandle_ctrl; 
void creat_task_ctrl(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_ctrl_entry, "ctrl", 128, NULL, 2, &TaskHandle_ctrl);
}
