#include "taskall.h"


void task_ctrl_entry(void* arg)
{

    myprintf("%s\r\n",__FUNCTION__);
    flight_start();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        uint8_t was_ready = flight_imu_ready();
        if (flight_get_data())
        {
            flight_pid_process();
        }
        // 即使 IMU 失败，仍要执行失联、停桨和故障保护。
        flight_motor_control();
        if (was_ready && !flight_imu_ready())
            myprintf("MPU6050 read fault, motors locked until reset\r\n");
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_ctrl; 
void creat_task_ctrl(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_ctrl_entry, "ctrl", 256, NULL, 3, &TaskHandle_ctrl);
}
