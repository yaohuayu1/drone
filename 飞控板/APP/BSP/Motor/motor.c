#include "motor.h"

Motor_Struct left_top_motor = {&htim3, TIM_CHANNEL_1, 0};
Motor_Struct left_bottom_motor = {&htim4, TIM_CHANNEL_4, 0};
Motor_Struct right_top_motor = {&htim2, TIM_CHANNEL_2, 0};
Motor_Struct right_bottom_motor = {&htim1, TIM_CHANNEL_3, 0};
void motor_start(Motor_Struct *motor)
{
    HAL_TIM_PWM_Start(motor->htim, motor->channel);
}

void motor_set_speed(Motor_Struct *motor, uint16_t speed)
{
    motor->speed = speed;
    if(speed > 1000)
    {
        motor->speed = 1000;
    }
    

    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel, motor->speed);
}
