#ifndef __TASKALL_H__
#define __TASKALL_H__
#include "sys.h"
#include "semphr.h"
#include <stdarg.h>
#include <string.h>
#include "tim.h"
#include "IP53505.h"
#include "LED.h"
#include "gpiopin.h"
#include "motor.h"
#include "Si24R1.h"
#include "mpu6050.h"
#include "flight.h"
#include "VL53L1X.h"
//连接状态
typedef enum
{
    REMOTE_CONNECTED = 0,
    REMOTE_DISCONNECTED,
}Remote_State;

// 飞控状态
typedef enum
{
    IDLE = 0,
    NORMAL,     
    FIX_HEIGHT,     // 辅助升降
    FAIL,           // 遥控失联
}Flight_State;

// 连续停桨满 1 分钟后上锁省电。唤醒和解锁是两个独立动作。
#define FLIGHT_STANDBY_MS  (1UL * 60UL * 1000UL)
typedef enum {
    FC_ACTIVE = 0, FC_SLEEP, FC_WAKING, FC_WAIT_LOW
} Standby_State;
extern volatile Standby_State standby_state;

typedef struct
{
    int16_t thr;
    int16_t yaw;
    int16_t pit;
    int16_t rol;
    uint8_t shutdown;   // 1 关机，2 独立急停
    uint8_t fix_height; // 定高键
}Remote_Data;
typedef enum
{
    FREE = 0,
    MAX,
    LEAVE_MAX,
    MIN,
    UNLOCK,
}Thr_state;


#endif
