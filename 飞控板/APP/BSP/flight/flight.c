#include "flight.h"
extern Remote_Data remote_data;
extern Flight_State flight_state;
Groy_Accel_struct gyro_accel_data = {0};
Groy_Accel_struct last_gyro_accel_data = {0};
Euler_struct euler_angle = {0};
// 外环符号与教�?(-7.0)相反：实测往后偏时输出同向推力，说明本板电机布局/IMU安装方向与教程板相反
PID_struct pitch_pid = {.Kp = -7.0, .Ki = 0.0, .Kd = 0.0};
PID_struct groy_y_pid = {.Kp = 3.0, .Ki = 0.0, .Kd = 0.5};
PID_struct roll_pid = {.Kp = -7.0, .Ki = 0.0, .Kd = 0.0};
PID_struct groy_x_pid = {.Kp = 3.0, .Ki = 0.0, .Kd = 0.5};
float groy_z_sum = 0;

Motor_Struct left_top_motor = {&htim3, TIM_CHANNEL_1, 0};
Motor_Struct left_bottom_motor = {&htim4, TIM_CHANNEL_4, 0};
Motor_Struct right_top_motor = {&htim2, TIM_CHANNEL_2, 0};
Motor_Struct right_bottom_motor = {&htim1, TIM_CHANNEL_3, 0};
void flight_start(void)
{
  mpu6050_init();
  TIM_Init();
  motor_start(&left_top_motor);
  motor_start(&left_bottom_motor);
  motor_start(&right_top_motor);
  motor_start(&right_bottom_motor);
}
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
//    groy_z_sum += (groy_y_pid * 2000.0 / 32768.0) * 0.006;
//    euler_angle.yaw = groy_z_sum;

    Common_IMU_GetEulerAngle(&gyro_accel_data,&euler_angle,0.006);
    //myprintf(":%.2f,%.2f,%.2f\n", euler_angle.pitch, euler_angle.roll, euler_angle.yaw);
    

}


void flight_pid_process(void)
{
  pitch_pid.target = (remote_data.pit - 500) / 50.0;
  pitch_pid.measure = euler_angle.pitch;
  groy_y_pid.measure = gyro_accel_data.gyro.gyro_y * 2000.0 / 32768.0;

  PID_Calc_Chain(&pitch_pid, &groy_y_pid);
  //myprintf(":%.2f,%.2f\n", groy_y_pid.err, groy_y_pid.output);
  roll_pid.target = (remote_data.rol - 500) / 50.0;
  roll_pid.measure = euler_angle.roll;
  groy_x_pid.measure = gyro_accel_data.gyro.gyro_x * 2000.0 / 32768.0;

  PID_Calc_Chain(&roll_pid, &groy_x_pid);

}


// clamp float speed into [0, max] before converting to int16, avoid overflow wrap
static int16_t motor_speed_clamp(float speed, float max_speed)
{
    if (speed > max_speed) speed = max_speed;
    if (speed < 0.0f) speed = 0.0f;
    return (int16_t)speed;
}

void flight_motor_control(void)
{
    float thr = (float)remote_data.thr;
    float y = groy_y_pid.output;
    float x = groy_x_pid.output;

    switch(flight_state)
    {
      case IDLE:
        left_top_motor.speed = 0;
        left_bottom_motor.speed = 0;
        right_top_motor.speed = 0;
        right_bottom_motor.speed = 0;
        break;
      case NORMAL:
      case FIX_HEIGHT:
        // FIX_HEIGHT has no altitude control yet: reuse NORMAL mixing so speed is not frozen
        left_top_motor.speed = motor_speed_clamp(thr + y - x, 600);
        left_bottom_motor.speed = motor_speed_clamp(thr - y - x, 600);
        right_top_motor.speed = motor_speed_clamp(thr + y + x, 600);
        right_bottom_motor.speed = motor_speed_clamp(thr - y + x, 600);
        break;
      case FAIL:
        left_top_motor.speed = 0;
        left_bottom_motor.speed = 0;
        right_top_motor.speed = 0;
        right_bottom_motor.speed = 0;
        break;
        default:
            break;
    }
    // speed already clamped to [0, 600] by motor_speed_clamp

    // 安全限制 => 当油门低�?50时强制停桨（与教程一致，避免解锁瞬间PID输出顶起电机�?
    if (remote_data.thr < 50)
    {
        left_top_motor.speed = 0;
        left_bottom_motor.speed = 0;
        right_top_motor.speed = 0;
        right_bottom_motor.speed = 0;
    }

    motor_set_speed(&left_top_motor);
    motor_set_speed(&left_bottom_motor);
    motor_set_speed(&right_top_motor);
    motor_set_speed(&right_bottom_motor);
}

