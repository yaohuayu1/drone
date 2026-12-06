#include "sys.h"

void task_host_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    while(1)
    {
        vTaskDelay(pdMS_TO_TICKS( 1000 ));
    }
}
static TaskHandle_t TaskHandle_host; 
void creat_task_host(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_host_entry, "host", 128, NULL, 2, &TaskHandle_host);
}
