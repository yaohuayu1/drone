#include "flight.h"
#include <string.h>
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
volatile Standby_State standby_state = FC_ACTIVE;
static volatile uint8_t imu_ready;
static uint8_t failures;
uint8_t flight_imu_ready(void)
{
    return imu_ready && (standby_state == FC_ACTIVE || standby_state == FC_WAIT_LOW);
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
    if (!flight_imu_ready()) return 0;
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
    static TickType_t last_tick;
    TickType_t now = xTaskGetTickCount();
    float dt = (float)(now - last_tick) / (float)configTICK_RATE_HZ;
    float y = groy_y_pid.output, x = groy_x_pid.output, z = groy_z_pid.output;
    float common, peak, mix[4];
    unsigned i;
    uint8_t enabled = standby_state == FC_ACTIVE && imu_ready && remote_link_fresh() &&
                      (flight_state == NORMAL || flight_state == FIX_HEIGHT);
    last_tick = now;

    // Emergency lock, IMU failure and link loss always bypass the slew limiter.
    if (enabled && vertical_step(remote_data.thr, dt))
    {
        flight_state = IDLE;  // completed final rundown, require a new unlock
        enabled = 0;
    }
    if (!enabled || !(vertical.pwm > 0.0f))
    {
        if (!enabled) vertical_reset();
        left_top_motor.speed = left_bottom_motor.speed = 0;
        right_top_motor.speed = right_bottom_motor.speed = 0;
    }
    else
    {
        common = vertical.pwm;
        if (z != z) z = 0.0f;
        if (z > YAW_MAX_PWM) z = YAW_MAX_PWM;
        if (z < -YAW_MAX_PWM) z = -YAW_MAX_PWM;
        z = (int16_t)z;
        mix[0] =  y - x + z;
        mix[1] = -y - x - z;
        mix[2] =  y + x - z;
        mix[3] = -y + x + z;
        // Shift the collective down first, preserving motor differences when
        // possible. Fade attitude authority during spool-up and final rundown.
        peak = 0.0f;
        for (i = 0; i < 4; ++i)
        {
            if (common < 150.0f) mix[i] *= common / 150.0f;
            if (mix[i] > common) mix[i] = common;
            if (mix[i] < -common) mix[i] = -common;
            if (mix[i] > peak) peak = mix[i];
        }
        if (common + peak > MOTOR_MAX_PWM) common = MOTOR_MAX_PWM - peak;
        left_top_motor.speed     = motor_speed_clamp(common + mix[0]);
        left_bottom_motor.speed  = motor_speed_clamp(common + mix[1]);
        right_top_motor.speed    = motor_speed_clamp(common + mix[2]);
        right_bottom_motor.speed = motor_speed_clamp(common + mix[3]);
    }
    motor_set_speed(&left_top_motor);
    motor_set_speed(&left_bottom_motor);
    motor_set_speed(&right_top_motor);
    motor_set_speed(&right_bottom_motor);
}

static void reset_pid_history(PID_struct *pid)
{
    pid->target = pid->measure = pid->err = pid->last_err = 0.0f;
    pid->integral = pid->output = 0.0f;
}

// A sleeping aircraft may be moved. Do not reuse old attitude or derivatives.
static void resume_sensors(void)
{
    unsigned i;
    Common_IMU_Reset();
    memset(&gyro_accel_data, 0, sizeof gyro_accel_data);
    memset(&last_gyro_accel_data, 0, sizeof last_gyro_accel_data);
    memset(&euler_angle, 0, sizeof euler_angle);
    for (i = 0; i < 3; ++i)
    {
        kfs[i].LastP = 0.02f;
        kfs[i].Now_P = kfs[i].Kg = kfs[i].out = 0.0f;
    }
    reset_pid_history(&pitch_pid);
    reset_pid_history(&roll_pid);
    reset_pid_history(&yaw_pid);
    reset_pid_history(&groy_x_pid);
    reset_pid_history(&groy_y_pid);
    reset_pid_history(&groy_z_pid);
    failures = 0;
    // Never clear an IMU fault previously latched until power cycle.
    if (imu_ready) imu_ready = mpu6050_restart();
    if (!imu_ready) myprintf("Wake: IMU fault, motors locked until reset\r\n");
}

// Only ctrl calls this function. The lower-priority radio task can request
// wake, but it cannot arm while asleep, calibrating or waiting for low throttle.
uint8_t flight_standby_update(void)
{
    static TickType_t idle_since;
    static uint8_t counting;
    TickType_t now;
    if (standby_state == FC_SLEEP) return 1;
    if (standby_state == FC_WAKING)
    {
        resume_sensors();
        standby_state = FC_WAIT_LOW;
        return 1;
    }

    if ((flight_state != IDLE && flight_state != NORMAL) ||
        remote_data.thr >= THR_MOTOR_START ||
        left_top_motor.speed || right_top_motor.speed ||
        left_bottom_motor.speed || right_bottom_motor.speed)
    {
        counting = 0;
        return 0;
    }
    now = xTaskGetTickCount();
    if (!counting)
    {
        idle_since = now;
        counting = 1;
        return 0;
    }
    if (now - idle_since < pdMS_TO_TICKS(FLIGHT_STANDBY_MS)) return 0;

    counting = 0;
    flight_state = IDLE;
    standby_state = FC_SLEEP;
    vertical_reset();
    flight_motor_control();  // keep all four PWM compare registers at zero
    if (!mpu6050_sleep()) myprintf("Standby: MPU6050 sleep command failed\r\n");
    return 1;
}
