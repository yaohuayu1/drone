#include "taskall.h"
void task_ctrl_entry(void* arg)
{
    myprintf("%s\r\n",__FUNCTION__);
    Key_init();
    Key_state state;
    while(1)
    {
        vTaskDelay(pdMS_TO_TICKS( 200 ));
    }
}
static TaskHandle_t TaskHandle_ctrl; 
void creat_task_ctrl(void)
{
    myprintf("%s\r\n",__func__);
    xTaskCreate(task_ctrl_entry, "ctrl", 256, NULL, 2, &TaskHandle_ctrl);
}
