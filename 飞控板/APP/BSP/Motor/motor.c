#include "motor.h"


void motor_start(Motor_Struct *motor)
{
    // 与教程一致：先确保占空比为0，再启动PWM，避免上电瞬间电机抖动
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel, 0);
    HAL_TIM_PWM_Start(motor->htim, motor->channel);
}

void motor_set_speed(Motor_Struct *motor)
{
    
    if (motor->speed > 1000)
    {
        myprintf("motor speed is too big\r\n");
        return;
    }
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel, motor->speed);
}
int16_t Speed_limit(int16_t speed, int16_t max_speed, int16_t min_speed)
{
    if (speed > max_speed)
    {
        return max_speed;
    }
    else if (speed < min_speed)
    {
        return min_speed;
    }
    return speed;
}
