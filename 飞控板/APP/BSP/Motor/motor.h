#ifndef __MOTOR_H__
#define __MOTOR_H__
#include "sys.h"

typedef struct 
{
    TIM_HandleTypeDef *htim;
    uint16_t channel;
    uint16_t speed;
}Motor_Struct;
void motor_start(Motor_Struct *motor);
void motor_set_speed(Motor_Struct *motor, uint16_t speed);
extern Motor_Struct left_top_motor;
extern Motor_Struct left_bottom_motor;
extern Motor_Struct right_top_motor;
extern Motor_Struct right_bottom_motor;
#endif
