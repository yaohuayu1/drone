#include "taskall.h"
Remote_Data remote_data = {.thr = 0, .pit = 500, .rol = 500, .yaw = 500, .fix_height = 0, .shutdown = 0};
TaskHandle_t power_task_handle;
extern Flight_State flight_state;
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
        taskENTER_CRITICAL();
        process_flight_state(res);
        taskEXIT_CRITICAL();
        if (flight_state == FAIL)
            myprintf("!! remote lost, motors locked\r\n");
        if (remote_data.shutdown)
        {
            // 仅在停桨区响应关机，避免飞行中误触直接断电。
            remote_data.shutdown = 0;
            if (remote_data.thr < THR_MOTOR_START && power_task_handle != NULL)
                xTaskNotifyGive(power_task_handle);
        }
        vTaskDelayUntil(&xLastWakeTime, 6);
    }
}
static TaskHandle_t TaskHandle_host; 
void creat_task_host(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_host_entry, "host", 256, NULL, 2, &TaskHandle_host);
}
