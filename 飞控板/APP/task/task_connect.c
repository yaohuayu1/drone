#include "taskall.h"

void task_host_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    Si24R1_init();




    printf("\r\n");
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        connect_task(combuf);
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_host; 
void creat_task_host(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_host_entry, "host", 256, NULL, 2, &TaskHandle_host);
}
