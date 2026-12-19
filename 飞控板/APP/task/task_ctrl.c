#include "taskall.h"

Groy_Accel_struct gyro_accel_data = {0};
void task_ctrl_entry(void* arg)
{

    myprintf("%s\r\n",__FUNCTION__);
    mpu6050_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        mpu6050_Get_Data(&gyro_accel_data);
//        myprintf(":%d,%d,%d\n",gyro_accel_data.gyro.gyro_x, 
//        gyro_accel_data.gyro.gyro_y,gyro_accel_data.gyro.gyro_z);
        myprintf(":%d,%d,%d\n",gyro_accel_data.accel.accel_x, 
               gyro_accel_data.accel.accel_y, gyro_accel_data.accel.accel_z);
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_ctrl; 
void creat_task_ctrl(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_ctrl_entry, "ctrl", 256, NULL, 2, &TaskHandle_ctrl);
}
