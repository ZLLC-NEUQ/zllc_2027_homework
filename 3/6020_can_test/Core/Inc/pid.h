#ifndef __PID_H
#define __PID_H
#include "main.h"

typedef struct PID{
    float kp;
    float ki;
    float kd;
    float error;
    float last1error;
    float last2error;
    float sumError;
    float Derror;
    float outmax;
    float Integralmax;
    float pid_out;
}PID;
float PID_Position_calculate(PID*pid,float target,float actual);
float out_limit(PID*pid);
float integral_limit(float value,float MAX);
void pid_init(PID *pid,float kp,float ki,float kd,float limit_value);
float Lowpass(float x,float*y_prev,float alpha);
void motor_6020_send(int16_t v1,int16_t v2,int16_t v3,int16_t v4);

#endif