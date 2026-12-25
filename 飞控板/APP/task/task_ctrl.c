#include "taskall.h"

extern Flight_State flight_state;
extern Remote_Data remote_data;

#define HEIGHT_ACQUIRE_MS   (6U * VL53L1X_PERIOD_MS)
#define HEIGHT_STALE_MS     (3U * VL53L1X_PERIOD_MS)

// Keil Watch: last result stays visible in NORMAL until the next request.
typedef enum {
    H_OFF = 0, H_WAIT = 1, H_LOCKED = 2, H_NO_SENSOR = 3,
    H_BAD_RANGE = 4, H_TIMEOUT = 5, H_LOW_THR = 6, H_BUS_ERROR = 7
} Height_State;
volatile Height_State height_status;

typedef struct {
    TickType_t tick;
    uint16_t mm;
    ToF_Status status;
} Height_Sample;

static volatile uint8_t sensor_ready;
static volatile uint32_t request_id;   // zero = no range samples requested
static volatile Height_Sample pending;
static TickType_t last_tick;

// 低优先级任务独占 I2C2。解锁后先丢掉上一轮留下的测距帧。
static void height_poll(void)
{
    static uint32_t flushed_id;
    uint32_t id = request_id;
    Height_Sample sample;
    if (!id) return;
    sample.tick = xTaskGetTickCount();
    sample.status = Int_VL53L1X_TryRead(&sample.mm);
    if (sample.status == TOF_WAIT) return;
    if (id != flushed_id && sample.status != TOF_IO_ERROR)
    {
        flushed_id = id;
        return;
    }

    // 只在交接结果时进入临界区。旧请求延迟返回的结果直接丢弃。
    taskENTER_CRITICAL();
    if (id == request_id && pending.status == TOF_WAIT) pending = sample;
    taskEXIT_CRITICAL();
}

// 测距任务独占 XSHUT 和 I2C2。休眠期间关闭激光，唤醒后重新初始化一次。
static void range_power_update(void)
{
    static uint8_t started;
    if (standby_state == FC_SLEEP)
    {
        if (started)
        {
            sensor_ready = 0;
            HAL_GPIO_WritePin(VX_XSHUT_GPIO_Port, VX_XSHUT_Pin, GPIO_PIN_RESET);
            started = 0;
        }
    }
    else if (!started)
    {
        started = 1;
        sensor_ready = VL53L1X_Init();
        if (!sensor_ready)
        {
            HAL_GPIO_WritePin(VX_XSHUT_GPIO_Port, VX_XSHUT_Pin, GPIO_PIN_RESET);
            height_status = H_NO_SENSOR;
        }
        else if (height_status == H_NO_SENSOR) height_status = H_OFF;
    }
}

static void task_height_entry(void *arg)
{
    TickType_t wake;
    const TickType_t period = pdMS_TO_TICKS(VL53L1X_PERIOD_MS);
    (void)arg;
    if (!I2C2_Init())
    {
        height_status = H_NO_SENSOR;
        vTaskDelete(NULL);
        return;
    }
    wake = xTaskGetTickCount();
    for (;;)
    {
        TickType_t now;
        range_power_update();
        if (sensor_ready) height_poll();
        // 以采样起点为基准。总线超时时跳过错过的周期，避免连续补读。
        now = xTaskGetTickCount();
        if (now - wake >= period) wake = now;
        vTaskDelayUntil(&wake, period);
    }
}

// 下面的状态切换和 PID 计算只在 ctrl 任务中执行。
static void height_stop(Height_State reason)
{
    taskENTER_CRITICAL();
    request_id = 0;
    pending.status = TOF_WAIT;
    taskEXIT_CRITICAL();
    vertical_range_lost();
    vertical_release();
    last_tick = 0;
    height_status = reason;
}

static void height_fault(Height_State reason)
{
    vertical_range_lost();
    if (flight_state == FIX_HEIGHT)
    {
        vertical_release();
        flight_state = NORMAL;
    }
    height_status = reason;
}

static void height_update(void)
{
    static uint32_t count;
    static TickType_t acquire_tick;
    TickType_t now, elapsed;
    Height_Sample sample;
    uint8_t retry;

    if ((flight_state != NORMAL && flight_state != FIX_HEIGHT) ||
        !flight_imu_ready() || !remote_link_fresh() || standby_state != FC_ACTIVE)
    {
        if (request_id) height_stop(H_OFF);
        return;
    }
    if (vertical.phase == V_FLARE)
    {
        if (request_id) height_stop(H_OFF);
        flight_state = NORMAL;
        return;
    }
    if (!sensor_ready)
    {
        if (request_id) height_stop(H_NO_SENSOR);
        height_fault(H_NO_SENSOR);
        return;
    }

    now = xTaskGetTickCount();
    if (!request_id)
    {
        if (++count == 0) ++count;
        request_id = count;
    }
    // A deliberate new edge may exit handover only with valid data now.
    // Never queue it across a fault or interrupt a landing rundown.
    retry = flight_state == FIX_HEIGHT && vertical.phase == V_RETURN;
    if (vertical.phase == V_LAND || retry)
        flight_state = NORMAL;
    if (vertical.phase != V_HOLD && vertical.phase != V_LAND && height_status == H_LOCKED)
        height_status = H_OFF;
    if (flight_state == FIX_HEIGHT)
    {
        if (vertical.phase == V_MANUAL)
        {
            vertical_begin();
            acquire_tick = now;
            height_status = H_WAIT;
        }
        if (vertical.phase == V_ACQUIRE &&
            (remote_data.thr < THR_MOTOR_START ||
             now - acquire_tick >= pdMS_TO_TICKS(HEIGHT_ACQUIRE_MS)))
        {
            height_status = remote_data.thr < THR_MOTOR_START ? H_LOW_THR : H_TIMEOUT;
            vertical_release();
            flight_state = NORMAL;
        }
    }
    else if (vertical.phase == V_ACQUIRE || vertical.phase == V_HOLD)
    {
        vertical_release();
        height_status = H_OFF;
        return;
    }

    if (vertical.good && now - last_tick >= pdMS_TO_TICKS(HEIGHT_STALE_MS))
    {
        if (vertical.phase == V_ACQUIRE && !vertical.airborne) vertical_range_lost();
        else height_fault(H_TIMEOUT);
        return;
    }
    taskENTER_CRITICAL();
    sample = pending;
    pending.status = TOF_WAIT;
    taskEXIT_CRITICAL();
    if (sample.status == TOF_IO_ERROR) { height_fault(H_BUS_ERROR); return; }
    if (sample.status != TOF_WAIT)
    {
        elapsed = sample.tick - last_tick;
        if (sample.status != TOF_VALID || now - sample.tick >= pdMS_TO_TICKS(HEIGHT_STALE_MS) ||
            !vertical_sample(sample.mm, Common_IMU_GetTiltCosine(),
                             Common_IMU_GetNormAccZ() / 16384.0f,
                             (float)elapsed / (float)configTICK_RATE_HZ, remote_data.thr))
        {
            vertical_missed();
            if (vertical.phase == V_HOLD || vertical.phase == V_LAND)
                height_status = H_BAD_RANGE;
            return;
        }
        last_tick = sample.tick;
    }
    // Prefer a pending frame, otherwise use a recent manual-mode observation.
    // Stale or rejected data must never be treated as a new height lock.
    if ((vertical.phase == V_ACQUIRE || retry) &&
        now - last_tick <= pdMS_TO_TICKS(VL53L1X_PERIOD_MS) &&
        remote_data.thr >= THR_MOTOR_START && Common_IMU_GetTiltCosine() >= 0.90f &&
        vertical_capture(remote_hold_stick()))
    {
        flight_state = FIX_HEIGHT;
        height_status = H_LOCKED;
        return;
    }
    if (sample.status == TOF_WAIT) return;
    if (vertical.phase == V_HOLD || vertical.phase == V_LAND)
        height_status = H_LOCKED;
    else if (vertical.phase == V_FLARE)
    {
        height_stop(H_OFF);
        flight_state = NORMAL;
    }
}

// 仅省电待机时使用 Cortex-M3 的普通 Sleep，不暂停 SysTick 或无线接收。
void vApplicationIdleHook(void)
{
    if (standby_state == FC_SLEEP)
    {
        __DSB();
        __WFI();
        __ISB();
    }
}

void task_ctrl_entry(void *arg)
{
    TickType_t wake;
    (void)arg;
    myprintf("%s\r\n", __FUNCTION__);
    flight_start();
    wake = xTaskGetTickCount();
    for (;;)
    {
        uint8_t was_ready;
        if (flight_standby_update())
        {
            if (request_id) height_stop(H_OFF);
            vTaskDelay(pdMS_TO_TICKS(24));
            // 校准可能超过一秒，重新对齐周期以免唤醒时补跑数百次控制。
            wake = xTaskGetTickCount();
            continue;
        }
        was_ready = flight_imu_ready();
        if (flight_get_data()) flight_pid_process();
        height_update();
        // 每 6 ms 执行原有的停桨、失联和故障保护。
        flight_motor_control();
        if (was_ready && !flight_imu_ready())
            myprintf("MPU6050 read fault, motors locked until reset\r\n");
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(6));
    }
}

static TaskHandle_t TaskHandle_ctrl;
void creat_task_ctrl(void)
{
    myprintf("%s\r\n", __func__);
    if (xTaskCreate(task_ctrl_entry, "ctrl", 256, NULL, 3, &TaskHandle_ctrl) == pdPASS)
    {
        if (xTaskCreate(task_height_entry, "range", 256, NULL, 1, NULL) != pdPASS)
            height_status = H_NO_SENSOR;
    }
}
