#ifndef __PID_H__
#define __PID_H__


#include "sys.h"
#define PID_PERIOD 0.006

typedef struct 
{
    float Kp;       //比例系数
    float Ki;       //积分系数
    float Kd;       //微分系数
    float measure;  //测量值
    float target;   //目标值
    float err;      //误差值
    float last_err; //上一次误差
    float integral; //误差积分
    float output;   //输出值
} PID_struct;

void PID_Calc(PID_struct *pid);
void PID_Calc_Chain(PID_struct *out_pid, PID_struct *in_pid);

#endif
