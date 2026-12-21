#ifndef __MOTOR_H__
#define __MOTOR_H__
#include "sys.h"
typedef struct 
{
    TIM_HandleTypeDef *htim;
    uint16_t channel;
    int16_t speed;
}Motor_Struct;
void motor_start(Motor_Struct *motor);
void motor_set_speed(Motor_Struct *motor);
int16_t Speed_limit(int16_t speed, int16_t max_speed, int16_t min_speed);

#endif
