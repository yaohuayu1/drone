#include "taskall.h"


void task_ctrl_entry(void* arg)
{

    myprintf("%s\r\n",__FUNCTION__);
    flight_start();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        //第一步，算欧拉角
        flight_get_data();
        
        //第二部，根据欧拉角进行pid计算
        flight_pid_process();

        //
        flight_motor_control();
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_ctrl; 
void creat_task_ctrl(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_ctrl_entry, "ctrl", 256, NULL, 3, &TaskHandle_ctrl);
}
