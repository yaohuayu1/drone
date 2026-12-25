#ifndef __COMMON_IMU_H
#define __COMMON_IMU_H
#include "sys.h"
#include "math.h"
#include "mpu6050.h"
/* 表示四元数的结构体 */
typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
} Quaternion_Struct;

extern float RtA;
extern float Gyro_G;
extern float Gyro_Gr;

void Common_IMU_Reset(void);
void Common_IMU_GetEulerAngle(Groy_Accel_struct *gyroAccel,
                              Euler_struct *eulerAngle,
                              float dt);
float Common_IMU_GetNormAccZ(void);
float Common_IMU_GetTiltCosine(void);

#endif
