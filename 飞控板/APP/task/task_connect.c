#include "taskall.h"
Remote_Data remote_data = {.thr = 0, .pit = 500, .rol = 500, .yaw = 500, .fix_height = 0, .shutdown = 0};
TaskHandle_t power_task_handle;
void task_host_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    Si24R1_init();
    printf("\r\n");
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t res = 0;
    while(1)
    {
        res = receive_data();
        connect_state(res);
        // 3. 处理关机命令
        if (remote_data.shutdown == 1)
        {
            // 使用Int_IP5305T_shutdown 关机  功能可以实现  但是项目结构比较奇怪
            // Int_IP5305T_shutdown();

            // 使用freeRTOS直接任务通知 => 通知电源任务 => 执行关机
            if (power_task_handle != NULL)
            {
                xTaskNotifyGive(power_task_handle);
            }
            remote_data.shutdown = 0;   // 处理完清零，避免丢包时重复触发
        }
        //处理飞机飞行状态
        process_flight_state();
        
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_host; 
void creat_task_host(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_host_entry, "host", 256, NULL, 2, &TaskHandle_host);
}
