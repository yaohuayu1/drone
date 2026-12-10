#include "taskall.h"

void task_joystick_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    Joystick_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        Joystick_data_deal();
        vTaskDelayUntil(&xLastWakeTime, 20);
    }
}
static TaskHandle_t TaskHandle_host; 
void creat_task_host(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_joystick_entry, "host", 256, NULL, 2, &TaskHandle_host);
}
