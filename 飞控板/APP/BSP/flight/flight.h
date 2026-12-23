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
#include "VL53L1X.h"
void flight_start(void);
uint8_t flight_imu_ready(void);
uint8_t flight_get_data(void);
void flight_pid_process(void);
void flight_motor_control(void);
void flight_fix_height_pid_process(void);
#endif
