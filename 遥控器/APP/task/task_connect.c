#include "taskall.h"
void task_connect_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    Si24R1_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        connect_task();
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_listen; 
void creat_task_listen(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_connect_entry, "listen", 256, NULL, 3, &TaskHandle_listen);
}
