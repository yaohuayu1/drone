#include "taskall.h"


Flight_State flight_state = NORMAL;
Remote_State remote_state = REMOTE_CONNECTED;
void task_listen_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    led_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
        LED_task(remote_state, flight_state);
        vTaskDelayUntil(&xLastWakeTime, 100);
    }
}
static TaskHandle_t TaskHandle_listen; 
void creat_task_listen(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_listen_entry, "listen", 256, NULL, 1, &TaskHandle_listen);
}
