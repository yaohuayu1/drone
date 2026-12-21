#include "pid.h"


void PID_Calc(PID_struct *pid)
{
    pid->err = pid->measure - pid->target;      //Îó²î¼ÆËã
    pid->integral += pid->err;                  //»ý·ÖÎó²î
    if(pid->last_err == 0)
    {
        pid->last_err = pid->err;
    }
    float der = pid->err - pid->last_err;       //Î¢·ÖÎó²î

    pid->output = pid->Kp * pid->err + (pid->Ki * pid->integral * PID_PERIOD) + (pid->Kd * der / PID_PERIOD);   
    
    pid->last_err = pid->err;
}


void PID_Calc_Chain(PID_struct *out_pid,PID_struct *in_pid)
{
    PID_Calc(out_pid);
    in_pid->target = out_pid->output;
    PID_Calc(in_pid);
}
