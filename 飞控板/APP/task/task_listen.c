#include "taskall.h"


Flight_State flight_state = NORMAL;
Remote_State remote_state = REMOTE_CONNECTED;
void task_listen_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    led_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t count = 0;
    while(1)
    {
        count++;
        LED_task(remote_state, flight_state, count);
        vTaskDelayUntil(&xLastWakeTime, 100);
    }
}
static TaskHandle_t TaskHandle_listen; 
void creat_task_listen(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_listen_entry, "listen", 128, NULL, 2, &TaskHandle_listen);
}
