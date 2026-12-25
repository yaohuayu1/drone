#ifndef __FLIGHT_H__
#define __FLIGHT_H__

#include "sys.h"
#include "mpu6050.h"
#include "Com_filter.h"
#include "Com_imu.h"
#include "math.h"
#include "pid.h"
#include "motor.h"
#include "tim.h"
void flight_start(void);
uint8_t flight_standby_update(void);
uint8_t flight_imu_ready(void);
uint8_t flight_get_data(void);
void flight_pid_process(void);
void flight_motor_control(void);

// Height in mm. Zero means no target has been acquired.
extern uint16_t fix_height;
void flight_height_reset(void);
void flight_fix_height_pid_process(uint16_t distance_mm, float dt_s);
#endif
