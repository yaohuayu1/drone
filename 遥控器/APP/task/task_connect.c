#include "taskall.h"
void task_connect_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    Si24R1_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        connect_task();
        // 故障超时后不能连续补发，给低优先级的按键/摇杆任务留出时间。
        if (xTaskGetTickCount() - xLastWakeTime >= pdMS_TO_TICKS(6))
        {
            vTaskDelay(1);
            xLastWakeTime = xTaskGetTickCount();
        }
        else
            vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(6));
    }
}
static TaskHandle_t TaskHandle_listen; 
void creat_task_listen(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_connect_entry, "listen", 256, NULL, 3, &TaskHandle_listen);
}
