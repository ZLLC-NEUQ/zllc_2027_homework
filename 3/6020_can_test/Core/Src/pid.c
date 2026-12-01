#include "pid.h"
#include "fdcan.h"

void pid_init(PID *pid,float kp,float ki,float kd,float limit_value)
{pid->kp=kp;
 pid->ki=ki;
 pid->kd=kd;
 pid->last1error=pid->last2error=pid->error=pid->sumError=pid->pid_out=0;
pid->Integralmax=pid->outmax=limit_value;
}

float integral_limit(float value,float MAX)
{if(value>MAX){value=MAX;}
    
if(value<-MAX)
{value=-MAX;}


return value;
}

float out_limit(PID*pid)
{   if(pid->pid_out>pid->outmax) {pid->pid_out=pid->outmax;}
if(pid->pid_out<-pid->outmax) {pid->pid_out=-pid->outmax;}
return pid->pid_out;
}

float PID_Position_calculate(PID*pid,float target,float actual)
{pid->error=target-actual;

pid->sumError+=pid->error;

    if (pid->ki > 0.0001f)
    {
        pid->sumError = integral_limit(pid->sumError, pid->Integralmax / pid->ki);
    }
pid->Derror=pid->error-pid->last1error;

pid->pid_out=pid->kp*pid->error+integral_limit(pid->ki*pid->sumError,pid->Integralmax)
+pid->kd*pid->Derror;

pid->last1error=pid->error;
 return out_limit(pid);
}

float Lowpass(float x,float*y_prev,float alpha)
{
 *y_prev=alpha*x+(1-alpha)*(*y_prev);

return *y_prev;}

void motor_6020_send(int16_t v1,int16_t v2,int16_t v3,int16_t v4)
{FDCAN_TxHeaderTypeDef tx_header;
uint8_t data[8];
tx_header.Identifier = 0x1FE;      
tx_header.IdType=FDCAN_STANDARD_ID;
tx_header.TxFrameType=FDCAN_DATA_FRAME;
tx_header.DataLength=FDCAN_DLC_BYTES_8;
tx_header.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
tx_header.BitRateSwitch=FDCAN_BRS_OFF;
tx_header.FDFormat=FDCAN_CLASSIC_CAN;
tx_header.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
tx_header.MessageMarker=0;

data[0]=(uint8_t)((uint16_t) v1>>8);data[1]=(uint8_t)(v1&0xFF);
data[2]=(uint8_t)((uint16_t) v2>>8);data[3]=(uint8_t)(v2&0xFF);
data[4]=(uint8_t)((uint16_t) v3>>8);data[5]=(uint8_t)(v3&0xFF);
data[6]=(uint8_t)((uint16_t) v4>>8);data[7]=(uint8_t)(v4&0xFF);

HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&tx_header,data);
}
