#include "pid.h"

void pid_init(pid_st *pid, float kp, float ki,float kd,float i_max,float out_max,float slew)
{
    pid->kp = kp;
    pid->ki = ki;   
    pid->kd = kd;   
    pid->i_max = i_max;
    pid->out_max = out_max;
    pid->slew = slew;
    pid_reset(pid);
}
void pid_reset(pid_st *pid)
{
    pid->integ=0.0f;
    pid->last_error=0.0f;
    pid->out=0.0f;
}
float pid_calc(pid_st *pid, float target, float actual, float dt)
{
    float err,out,step;
    if(dt<=0) return pid->out;//对参数时间的保护写法
    err = target - actual;

    //积分和限幅
    pid->integ += err * dt;
    if (pid->integ > pid->i_max) pid->integ = pid->i_max;
    if (pid->integ < -pid->i_max) pid->integ = -pid->i_max;

    out=pid->kp * err + 
        pid->ki * pid->integ + 
        pid->kd * (err - pid->last_error) / dt;
    
    pid->last_error = err;

    //变化量限制放置突变   
    step = out - pid->out;

    if(step>pid->slew) step = pid->slew;
    if(step<-pid->slew) step = -pid->slew;
    pid->out+=step;
    if (pid->out>pid->out_max) step = pid->out_max - pid->out;;
    if (pid->out<-pid->out_max) step = -pid->out_max - pid->out;
    
    return pid->out;
}
