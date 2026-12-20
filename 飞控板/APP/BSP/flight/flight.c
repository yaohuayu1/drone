#include "flight.h"

Groy_Accel_struct gyro_accel_data = {0};
Groy_Accel_struct last_gyro_accel_data = {0};
Euler_struct euler_angle = {0};
float groy_z_sum = 0;
void flight_get_data(void)
{
    mpu6050_Get_Data(&gyro_accel_data);

    gyro_accel_data.gyro.gyro_x = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_x, last_gyro_accel_data.gyro.gyro_x);
    gyro_accel_data.gyro.gyro_y = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_y, last_gyro_accel_data.gyro.gyro_y);
    gyro_accel_data.gyro.gyro_z = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_z, last_gyro_accel_data.gyro.gyro_z);
    last_gyro_accel_data.gyro.gyro_x = gyro_accel_data.gyro.gyro_x;
    last_gyro_accel_data.gyro.gyro_y = gyro_accel_data.gyro.gyro_y;
    last_gyro_accel_data.gyro.gyro_z = gyro_accel_data.gyro.gyro_z;

    gyro_accel_data.accel.accel_x = Common_Filter_KalmanFilter(&kfs[0], gyro_accel_data.accel.accel_x);
    gyro_accel_data.accel.accel_y = Common_Filter_KalmanFilter(&kfs[1], gyro_accel_data.accel.accel_y);
    gyro_accel_data.accel.accel_z = Common_Filter_KalmanFilter(&kfs[2], gyro_accel_data.accel.accel_z);
    //myprintf(":%d,%d,%d\n",gyro_accel_data.gyro.gyro_x,
      //      gyro_accel_data.gyro.gyro_y,gyro_accel_data.gyro.gyro_z);
    //myprintf(":%d,%d,%d\n",gyro_accel_data.accel.accel_x, 
               //gyro_accel_data.accel.accel_y, gyro_accel_data.accel.accel_z);
//    euler_angle.pitch = atan2(gyro_accel_data.accel.accel_x * 1.0, gyro_accel_data.accel.accel_z) / 3.1415926 * 180;
//    euler_angle.roll = atan2(gyro_accel_data.accel.accel_y * 1.0, gyro_accel_data.accel.accel_z) / 3.1415926 * 180;
//    groy_z_sum += (gyro_accel_data.gyro.gyro_z * 2000.0 / 32768.0) * 0.006;
//    euler_angle.yaw = groy_z_sum;

    Common_IMU_GetEulerAngle(&gyro_accel_data,&euler_angle,0.006);
    myprintf(":%.2f,%.2f,%.2f\n", euler_angle.pitch, euler_angle.roll, euler_angle.yaw);

  }
