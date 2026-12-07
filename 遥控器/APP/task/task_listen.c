#include "sys.h"
void task_listen_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    while(1)
    {
        vTaskDelay(pdMS_TO_TICKS( 1000 ));
    }
}
static TaskHandle_t TaskHandle_listen; 
void creat_task_listen(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_listen_entry, "listen", 128, NULL, 2, &TaskHandle_listen);
}
