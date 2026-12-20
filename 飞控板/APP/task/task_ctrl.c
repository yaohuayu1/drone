#include "taskall.h"


void task_ctrl_entry(void* arg)
{

    myprintf("%s\r\n",__FUNCTION__);
    mpu6050_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        flight_get_data();
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_ctrl; 
void creat_task_ctrl(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_ctrl_entry, "ctrl", 256, NULL, 2, &TaskHandle_ctrl);
}
