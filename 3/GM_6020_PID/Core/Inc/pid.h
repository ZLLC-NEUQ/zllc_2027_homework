#ifndef __PID_H__
#define __PID_H__

typedef struct
{
    float kp,ki,kd;
    float i_max;
    float out_max;
    float slew;//每拍最大变化量
    float integ;//积分误差累加参数
    float last_error;
    float out;
} pid_st;

void pid_init(pid_st *pid,  
    float kp,
    float ki,
    float kd,
    float i_max,
    float out_max,
    float slew);

void pid_reset(pid_st *pid);
float pid_calc(pid_st *pid, float target,float actual,float dt);
#endif 