#include "taskall.h"
extern Flight_State flight_state;
uint16_t fix_height = 0;
static uint8_t height_flag = 0;

void task_ctrl_entry(void* arg)
{

    myprintf("%s\r\n",__FUNCTION__);
    I2C2_Init();
    flight_start();
    VL53L1X_Init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        uint8_t was_ready = flight_imu_ready();
        if (flight_get_data())
        {
            flight_pid_process();
        }
        // 即使 IMU 失败，仍要执行失联、停桨和故障保护。
        
                uint16_t distance = Int_VL53L1X_GetDistance();

        // 判断是否进入定高模式
        if (flight_state == FIX_HEIGHT)
        {
            if (height_flag == 0 && distance > 0)
            {
                // 第一次进入定高模式，记录当前高度
                fix_height = distance;
                height_flag = 1;
            }
            flight_fix_height_pid_process();
        }
        else
        {
            // 退出定高模式，允许下次重新记录
            height_flag = 0;
            fix_height = 0;
        }
        
        
        
        flight_motor_control();
        if (was_ready && !flight_imu_ready())
            myprintf("MPU6050 read fault, motors locked until reset\r\n");
        // 获取当前实际高度

        // 打印实际高度和目标高度
        
//        myprintf(":%d,%d\n", distance, fix_height);
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_ctrl; 
void creat_task_ctrl(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_ctrl_entry, "ctrl", 256, NULL, 3, &TaskHandle_ctrl);
}
