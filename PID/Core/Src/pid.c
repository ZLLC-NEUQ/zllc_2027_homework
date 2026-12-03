#include "pid.h"
 
pid_struct_t gimbal_yaw_speed_pid;
pid_struct_t gimbal_yaw_angle_pid;
 
void pid_init(pid_struct_t *pid,
              float kp,
              float ki,
              float kd,
              float i_max,
              float out_max)//PID初始化函数
{
  pid->kp      = kp;
  pid->ki      = ki;
  pid->kd      = kd;
  pid->i_max   = i_max;
  pid->out_max = out_max;
}
 static float normalize_angle_error(float error)
{
  const float pi = 3.14159265358979323846f;
  const float two_pi = 2.0f * pi;

  while (error > pi)
  {
    error -= two_pi;
  }
  while (error < -pi)
  {
    error += two_pi;
  }
  return error;
}

 
float pid_calc(pid_struct_t *pid, float ref, float fdb)//PID运算函数
{  
  pid->ref = ref;
  pid->fdb = fdb;
  pid->err[1] = pid->err[0];
  pid->err[0] = normalize_angle_error(pid->ref - pid->fdb);
  
  pid->p_out  = pid->kp * pid->err[0];
  pid->i_out += pid->ki * pid->err[0];
  pid->d_out  = pid->kd * (pid->err[0] - pid->err[1]);
  if (pid->i_out > pid->i_max)
  {
    pid->i_out = pid->i_max;
  }
  else if (pid->i_out < -pid->i_max)
  {
    pid->i_out = -pid->i_max;
  }
  
  pid->output = pid->p_out + pid->i_out + pid->d_out;
  if (pid->output > pid->out_max)
  {
    pid->output = pid->out_max;
  }
  else if (pid->output < -pid->out_max)
  {
    pid->output = -pid->out_max;
  }
  return pid->output;
}
 
void gimbal_PID_init()//角度环和速度环的PID初始化,只是初测出来的数据，具体还需要测试
{
	pid_init(&gimbal_yaw_speed_pid, 30, 0, 0, 30000, 30000);//P=30,I=0,D=0
	pid_init(&gimbal_yaw_angle_pid, 400, 0, 0, 0, 320);//P=400,I=0,D=0
}