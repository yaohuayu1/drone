#include "taskall.h"
extern void creat_task_ctrl(void);
extern void creat_task_host(void);
extern void creat_task_listen(void);
extern TaskHandle_t power_task_handle;
void cslock_init(void);
static SemaphoreHandle_t cslock; 
static int flag_init = 0;
void task_start_entry(void* arg)
{
    printf("%s\r\n",__FUNCTION__);
    
    //创建其他任务
    creat_task_ctrl();
    creat_task_host();
    creat_task_listen();
    uint8_t res = 0;
    while(1)
    {
        // // 每10s执行一次  =>  启动电源  避免自动关机
        // vTaskDelayUntil(&xLastWakeTime, POWER_TASK_PERIOD);

        // // 启动电源
        // Int_IP5305T_start();

        // 使用直接任务通知的接收方法实现10s处理一次
        // 一直等任务通知  直到收到通知res=1  或者  超时res=0
        res = ulTaskNotifyTake(pdTRUE, 10000);
        if(res != 0)
        {
            Int_IP5305T_shutdown();
        }
        else
        {
            Int_IP53505_Start();
        }
    }
}
void creat_task_start(void)
{
    printf("%s\r\n",__func__);
    // 句柄必须存到 power_task_handle，task_host 里关机通知就是发给它的
    xTaskCreate(task_start_entry, "start", 256, NULL, 4, &power_task_handle);
}


void cslock_init(void)
{
    if(flag_init == 1) return;
    cslock = xSemaphoreCreateMutex();
    if(cslock == NULL)
    {
        myprintf("err:%s\r\n", __func__);
        while(1);
    }
    flag_init = 1;
}
void cslock_get(void)
{
    if(flag_init == 0)
        return;
        //获取互斥锁
    int ret = xSemaphoreTake(cslock, 0xFFFFFFFF);
    if(ret == pdTRUE)
    {
        //成功了
    }
    else
    {
        //失败了
    }
}
void cslock_free(void)
{
    if(flag_init == 0)
        return;
        //释放互斥锁
    xSemaphoreGive(cslock);
}
void myprintf(char* format,...)
{
    if( flag_init == 0 ) return;
    
    char buf[256];		//最大可以打印的字符串长度
    
    va_list v_args;
    va_start( v_args,format );
    (void)vsnprintf( buf,sizeof(buf),format,v_args );
    va_end( v_args );

    cslock_get();
    printf("%s",buf);
    cslock_free();
}
