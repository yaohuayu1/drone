#include "flight.h"
extern Remote_Data remote_data;
extern Flight_State flight_state;
Groy_Accel_struct gyro_accel_data = {0};
Groy_Accel_struct last_gyro_accel_data = {0};
Euler_struct euler_angle = {0};
// Lesson 09: PID_Calc uses (measure - target). Keep the matching mixer signs.
#define MOTOR_MAX_PWM 700.0f
#define YAW_MAX_PWM   100
PID_struct pitch_pid = {.Kp = -7.0, .Ki = 0.0, .Kd = 0.0};
PID_struct groy_y_pid = {.Kp = 3.0, .Ki = 0.0, .Kd = 0.5};
PID_struct roll_pid = {.Kp = -7.0, .Ki = 0.0, .Kd = 0.0};
PID_struct groy_x_pid = {.Kp = 3.0, .Ki = 0.0, .Kd = 0.5};
PID_struct yaw_pid = {.Kp = -3.0f};
PID_struct groy_z_pid = {.Kp = -5.0f};
PID_struct fix_height_pid = {.Kp = 0.0, .Ki = 0.0, .Kd = 0.0};
static volatile uint8_t imu_ready;
extern uint16_t fix_height;
uint8_t flight_imu_ready(void)
{
    return imu_ready;
}

Motor_Struct left_top_motor = {&htim3, TIM_CHANNEL_1, 0};
Motor_Struct left_bottom_motor = {&htim4, TIM_CHANNEL_4, 0};
Motor_Struct right_top_motor = {&htim2, TIM_CHANNEL_2, 0};
Motor_Struct right_bottom_motor = {&htim1, TIM_CHANNEL_3, 0};
void flight_start(void)
{
  TIM_Init();
  motor_start(&left_top_motor);
  motor_start(&left_bottom_motor);
  motor_start(&right_top_motor);
  motor_start(&right_bottom_motor);
  imu_ready = mpu6050_init();
  if (imu_ready)
      myprintf("MPU6050 calibrated, ready for arming\r\n");
  else
      myprintf("MPU6050 init/calibration failed, motors locked\r\n");
}
uint8_t flight_get_data(void)
{
    static uint8_t failures;
    if (!imu_ready) return 0;
    if (!mpu6050_Get_Data(&gyro_accel_data))
    {
        // Never update the estimator with a partial sample. Latch repeated failures.
        if (++failures >= 3) imu_ready = 0;
        return 0;
    }
    failures = 0;

    gyro_accel_data.gyro.gyro_x = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_x, last_gyro_accel_data.gyro.gyro_x);
    gyro_accel_data.gyro.gyro_y = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_y, last_gyro_accel_data.gyro.gyro_y);
    gyro_accel_data.gyro.gyro_z = Common_Filter_LowPass(gyro_accel_data.gyro.gyro_z, last_gyro_accel_data.gyro.gyro_z);
    last_gyro_accel_data.gyro.gyro_x = gyro_accel_data.gyro.gyro_x;
    last_gyro_accel_data.gyro.gyro_y = gyro_accel_data.gyro.gyro_y;
    last_gyro_accel_data.gyro.gyro_z = gyro_accel_data.gyro.gyro_z;

    gyro_accel_data.accel.accel_x = Common_Filter_KalmanFilter(&kfs[0], gyro_accel_data.accel.accel_x);
    gyro_accel_data.accel.accel_y = Common_Filter_KalmanFilter(&kfs[1], gyro_accel_data.accel.accel_y);
    gyro_accel_data.accel.accel_z = Common_Filter_KalmanFilter(&kfs[2], gyro_accel_data.accel.accel_z);
    Common_IMU_GetEulerAngle(&gyro_accel_data, &euler_angle, PID_PERIOD);
    // Z angle is relative to the heading at arming. No compass on this board.
    if (flight_state == IDLE || flight_state == FAIL) euler_angle.yaw = 0.0f;
    return 1;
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

  yaw_pid.target = (remote_data.yaw - 500) / 50.0f;
  yaw_pid.measure = euler_angle.yaw;
  groy_z_pid.measure = gyro_accel_data.gyro.gyro_z * (2000.0f / 32768.0f);
  PID_Calc_Chain(&yaw_pid, &groy_z_pid);

}


// Bound in floating point before converting to the PWM compare value.
static int16_t motor_speed_clamp(float speed)
{
    if (!(speed > 0.0f)) return 0;
    if (speed > MOTOR_MAX_PWM) speed = MOTOR_MAX_PWM;
    return (int16_t)speed;
}

void flight_motor_control(void)
{
    float thr = remote_data.thr;
    float y = groy_y_pid.output;
    float x = groy_x_pid.output;
    float z = groy_z_pid.output;
    float fix = 0.0f;
    if (flight_state == FIX_HEIGHT)
    {
        fix = fix_height_pid.output;
    }
    // Lesson 09 truncates the yaw contribution before mixing.
    if (z != z) z = 0.0f;
    if (z > YAW_MAX_PWM) z = YAW_MAX_PWM;
    if (z < -YAW_MAX_PWM) z = -YAW_MAX_PWM;

    // FIX_HEIGHT is a mode indication only. Continue manual control in this mode.
    if (imu_ready && remote_link_fresh() && thr >= THR_MOTOR_START &&
        (flight_state == NORMAL || flight_state == FIX_HEIGHT))
    {
        z = (int16_t)z;
        left_top_motor.speed     = motor_speed_clamp(thr + y - x + z + fix);
        left_bottom_motor.speed  = motor_speed_clamp(thr - y - x - z + fix);
        right_top_motor.speed    = motor_speed_clamp(thr + y + x - z + fix);
        right_bottom_motor.speed = motor_speed_clamp(thr - y + x + z + fix);
    }
    else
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

void flight_fix_height_pid_process(void)
{
    fix_height_pid.target = fix_height;
    fix_height_pid.measure = Int_VL53L1X_GetDistance();
    PID_Calc(&fix_height_pid);
}
