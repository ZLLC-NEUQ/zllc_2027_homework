pid:大抵是用于闭环减少预计与实际之间的误差，然后呢实现闭环控制

细节：1. 首先那个教程要配置啥定时器，我没用我直接用的HAL\_Delay实现的似乎没有区别；

&#x20;        2.公式看不懂  大概通俗的讲就是{【KP能暴力的把误差掰小但是精度很小】      （kp过小摆不回去，过大就会摆的太狠（电机上就是能让他疯狂的震动））

&#x20;                                                       【ki能把那个剩下的一点误差积分还不咋地，然后给补的更小】

&#x20;                                                        【Kd主要是让这个kp的力适度的减小减小摆过头的可能】

&#x20;          3       代码（CSND）   typedef struct PID {

&#x09;	  float  Kp;         //  Proportional Const  P系数

&#x09;	 float  Ki;           //  Integral Const      I系数

&#x09;	 float  Kd;         //  Derivative Const    D系数

&#x09;	

&#x09;	float  PrevError ;          //  Error\[-2]  

&#x09;	float  LastError;          //  Error\[-1]  

&#x09;	float  Error;              //  Error\[0 ]  

&#x09;	float  DError;            //pid->Error - pid->LastError	

&#x09;	float  SumError;           //  Sums of Errors  

&#x09;	

&#x09;	float  output;

&#x09;	

&#x09;	float  Integralmax;      //积分项的最大值

&#x09;	float  outputmax;        //输出项的最大值

} PID;



//为了防止积分项过度累积，引入积分项的限幅是一种常见的做法。

//限制积分项的幅值可以防止积分项过度增加，从而限制了系统的累积误差。这样可以避免系统过度响应或者不稳定。

float abs\_limit(float value, float ABS\_MAX)   //积分限幅，设置最大值。

{

&#x09;if(value > ABS\_MAX)

&#x09;	value = ABS\_MAX;



&#x09;if(value< -ABS\_MAX)

&#x09;	value = -ABS\_MAX;

&#x09;return value;

}





//函数里传入指针，修改时会修改指针里的值。

float PID\_Position\_Calc(PID \*pid, float Target\_val, float Actual\_val)  //位置式PID

{   



&#x09;pid->Error = Target\_val - Actual\_val;      //与pid P系数相乘。比例误差值 当前差值=目标值-实际值

&#x09;pid->SumError += pid->Error;                 //与pid I系数相乘。稳态误差值 误差相加作为误差总和，给积分项

&#x09;pid->DError = pid->Error - pid->LastError;   //与pid D系数相乘。 微分项-消除震荡



&#x09;pid->output =   pid->Kp\* pid->Error +        

&#x09;				abs\_limit( pid->Ki\* pid->SumError, pid->Integralmax ) +   

&#x09;				pid->Kd\* pid->DError ;  

&#x09;							

&#x20;  pid->LastError = pid->Error; //更新误差

&#x20;  

&#x20; //限制输出最大值，防止出现突发意外。输出outputmax的最大值

&#x09;if(pid->output > pid->outputmax )  pid->output = pid->outputmax; 

&#x09;if(pid->output < - pid->outputmax )  pid->output = -pid->outputmax;

&#x09;

&#x09;return pid->output ;   //输出为pwm值

}



//PID初始化

void PID\_Init(PID \*pid, float Kp , float Ki , float Kd , float Limit\_value)  

{  

&#x09;pid->Kp= Kp;

&#x09;pid->Ki= Ki;

&#x09;pid->Kd= Kd;

&#x09;

&#x09;pid->PrevError =pid->LastError = pid->Error =pid->SumError= pid->output =  0; 

&#x09;pid->Integralmax = pid->outputmax  = Limit\_value;

}  

&#x20;（额这个是实在有点难，略微不懂啊）







4\.调用        先用Init初始化 KP  KI  KD 在给个限幅（输出值的限幅）

&#x20;                然后就可以调用PID\_Position\_Calc这个函数了。 ！！！！！（我有点不太明白输入不同的含义的变量所得到的输出量含义的对应关系）





5\.调试           先调kp   啥时候能在目标附近震荡啥时候差不多  。

&#x20;                   再调整kd     啥时候震荡的不那么狠啥时候结束。

&#x20;                最后是ki     啥时候那个一涅涅的误差你能接收啥时侯结束。







工具的学习：OZONE：非常轮椅的调试软件，可视化还是太无解了，我认为就是keil的Dbug   promax模式，唯一缺点就是真的只能Dbug，改代码还得回keil 然后Rbuild一下。















