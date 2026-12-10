#include "taskall.h"
void task_ctrl_key_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    Key_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        Key_data_deal();
        vTaskDelayUntil(&xLastWakeTime, 20);
    }
}
static TaskHandle_t TaskHandle_ctrl; 
void creat_task_ctrl(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_ctrl_key_entry, "ctrl", 256, NULL, 2, &TaskHandle_ctrl);
}
