md文档说明：代码说明L5-9
            遗留问题L10-13
            目前学习阶段L17-19
            pid及滤波L27-L508；(代码来自博客，总结文字来自个人)
            学习pid及滤波期间遇到的问题及ai解答L510-



代码说明：  删除了不需要的但博客中有的pwm设置及编码器的读取；
            fdcan的代码部分参照以前can博客的复制及ai帮助其改为fdcan，（fdcan无列表模式只能设置为掩码模式）。
            pid及一阶滤波的代码部分几乎全来自博客，但是由于当时没有调好，ai帮我增加了lpf及enc的inited及enc部分的过180度改变。

遗留的问题：
    为什么单独的p做不到0误差？
    在实际调试过程中为什么d的变化对速度图像没有什么改变（速度从0调到100再到200，d的值从0.001-0.01-1-10）？
    为什么kp较小了电机不转了，不是应该缓慢上涨吗（对于此代码kp=7不转8转）(kp=7时会在一开始出现一个峰)？是电机摩擦的问题吗？
    为什么电压控制不了此电机？


目前学习阶段：
        对各软件debug的调试仍然不熟悉，后期需要加以学习。
        遇到问题过分依赖ai，缺乏自我解决问题能力。
        已经学会ozone基本操作，观察图像，watch窗口在线调试等。
        对于git的操作仍然不熟练。






pid原理：
    实现闭环控制：实现测量>比较>自动修正。实现一个反馈调控的过程，使精细的任务可以被准确完成。
    关键公式：u = Kp·e  +  Ki·∫e dt  +  Kd·de/dt
    关键项：    kp：比例项：误差越大，给的力越大，但是过大会震荡。
                ki：积分项：把历史误差攒起来，消掉静差。
                kd：微分项，预测趋势，抑制超调
    需要的操作：
        积分限幅：
            防止积分项过大引起较大震荡。
            代码：
            
                float abs_limit(float value, float ABS_MAX)   //积分限幅，设置最大值。
                {
                    if(value > ABS_MAX)
                        value = ABS_MAX;

                    if(value< -ABS_MAX)
                        value = -ABS_MAX;
                    return value;
                }
        输出值限幅：
            限制输出最大值，防止出现突发意外。输出outputmax的最大值
                if(pid->output > pid->outputmax )  pid->output = pid->outputmax; 
                if(pid->output < - pid->outputmax )  pid->output = -pid->outputmax
    
    pid的分类
        位置式：
            公式：Pwm = Kp*e(k) + Ki*∑e(k) + Kd[e(k)-e(k-1)]

                e(k)：本次偏差
                e(k-1)：上一次的偏差
                ∑e(k)：e(k) 偏差的累积和；其中 k 为 1,2,,k;
                Pwm：输出
                Kp：比例项参数
                Ki：积分项参数
                Kd：微分项参数
            代码：
                typedef struct PID {
                    float  Kp;         //  Proportional Const  P系数
                    float  Ki;           //  Integral Const      I系数
                    float  Kd;         //  Derivative Const    D系数
                            
                    float  PrevError ;          //  Error[-2]  
                    float  LastError;          //  Error[-1]  
                    float  Error;              //  Error[0 ]  
                    float  DError;            //pid->Error - pid->LastError	
                    float  SumError;           //  Sums of Errors  
                            
                    float  output;
                            
                    float  Integralmax;      //积分项的最大值
                    float  outputmax;        //输出项的最大值
                    } PID;

                    //为了防止积分项过度累积，引入积分项的限幅是一种常见的做法。
                    //限制积分项的幅值可以防止积分项过度增加，从而限制了系统的累积误差。这样可以避免系统过度响应或者不稳定。
                    float abs_limit(float value, float ABS_MAX)   //积分限幅，设置最大值。
                    {
                        if(value > ABS_MAX)
                            value = ABS_MAX;

                        if(value< -ABS_MAX)
                            value = -ABS_MAX;
                        return value;
                    }


                    //函数里传入指针，修改时会修改指针里的值。
                    float PID_Position_Calc(PID *pid, float Target_val, float Actual_val)  //位置式PID
                    {   

                        pid->Error = Target_val - Actual_val;      //与pid P系数相乘。比例误差值 当前差值=目标值-实际值
                        pid->SumError += pid->Error;                 //与pid I系数相乘。稳态误差值 误差相加作为误差总和，给积分项
                        pid->DError = pid->Error - pid->LastError;   //与pid D系数相乘。 微分项-消除震荡

                        pid->output =   pid->Kp* pid->Error +        
                                        abs_limit( pid->Ki* pid->SumError, pid->Integralmax ) +   
                                        pid->Kd* pid->DError ;  
                                                    
                    pid->LastError = pid->Error; //更新误差
                    
                    //限制输出最大值，防止出现突发意外。输出outputmax的最大值
                        if(pid->output > pid->outputmax )  pid->output = pid->outputmax; 
                        if(pid->output < - pid->outputmax )  pid->output = -pid->outputmax;
                        
                        return pid->output ;   //输出为pwm值
                    }

                    //PID初始化
                    void PID_Init(PID *pid, float Kp , float Ki , float Kd , float Limit_value)  
                    {  
                        pid->Kp= Kp;
                        pid->Ki= Ki;
                        pid->Kd= Kd;
                        
                        pid->PrevError =pid->LastError = pid->Error =pid->SumError= pid->output =  0; 
                        pid->Integralmax = pid->outputmax  = Limit_value;
                    }  






                    #include "sys.h"

                    PID postion_pid;
                    float Encoder_Speed =0;
                    float Position =0;
                    float Speed=0;
                    float Target_val =500;

                    int main()
                    {
                        Time2_Init(10000-1,7200-1); //定时器2用于定时 10000*7200/72 = 1s
                        Encoder_Init();  //定时器4的编码器
                        Motor_PWM_Init(7200-1,0); //定时器1，初始化pwm输出
                        PID_Init(&postion_pid, 1.0, 0, 1.0, 7000);
                        
                        while(1)
                        {
                        
                        }
                    }

                    //---- 获得电机的脉冲
                    int16_t Encoder_Get(void)
                    {
                        int16_t Temp;
                        Temp = TIM_GetCounter(TIM4); //获取编码器当前值
                        TIM_SetCounter(TIM4, 0);  //将编码器计数器清0
                        return Temp;
                    }

                    //设置pwm
                    void Set_Pwm(int motor_pwm)
                    {
                        TIM_SetCompare4(TIM1, motor_pwm);
                    }

                    void MotorControl(void)
                    {
                        Encoder_Speed = Encoder_Get();//1.获取电机1s的脉冲数。即1s获取的脉冲数。即速度
                        Position +=Encoder_Speed ; //累计实际脉冲数。与时间无关。即总路程
                        
                        Speed=PID_Position_Calc(&postion_pid, Target_val , Position);//2.输入增量式PID计算
                        Set_Pwm(Speed);  //3.PWM输出给电机
                        //set_computer_value(SEND_FACT_CMD, CURVES_CH2, &Encoder_Speed, 1);   /*4.给上位机通道2发送实际的电机速度值*/
                    }



                    void TIM2_IRQHandler(void)  //定时器中断函数，1s进一次中断
                    {
                        if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
                        {
                            MotorControl();
                            TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
                        }
                    }


        位置式：
            公式：
                Pwm += Kp[e(k)-e(k-1)] + Ki*e(k) + Kd[e(k)-2e(k-1)+e(k-2)]

                e(k)：本次偏差
                e(k-1)：上一次的偏差
                e(k-2)：上上次的偏差
                Kp：比例项参数
                Ki：积分项参数
                Kd：微分项参数
                Pwm：代表增量输出
            代码：
                typedef struct PID {
                float  Kp;         //  Proportional Const  P系数
                float  Ki;           //  Integral Const      I系数
                        float  Kd;         //  Derivative Const    D系数
                        
                float  PrevError ;          //  Error[-2]  
                float  LastError;          //  Error[-1]  
                float  Error;              //  Error[0 ]  
                float  DError;            //pid->Error - pid->LastError	
                float  SumError;           //  Sums of Errors  
                        
                float  output;
                        
                float  Integralmax;      //积分项的最大值
                float  outputmax;        //输出项的最大值
                } PID;


                float PID_Incremental_Calc(PID *pid, float Target_val, float Actual_val)  
                {  
                    pid->Error = Target_val- Actual_val;                        

                    pid->output  +=  pid->Kp* ( pid->Error - pid->LastError )+   
                                    pid->Ki* pid->Error +   
                                    pid->Kd* ( pid->Error +  pid->PrevError - 2*pid->LastError);  
                                                
                    pid->PrevError = pid->LastError;  
                    pid->LastError = pid->Error;

                    if(pid->output > pid->outputmax )    pid->output = pid->outputmax;
                    if(pid->output < - pid->outputmax )  pid->output = -pid->outputmax;
                    
                    return pid->output ;   //输出为pwm值
                }

                //PID初始化
                void PID_Init(PID *pid, float Kp , float Ki , float Kd , float Limit_value)  
                {  
                    pid->Kp= Kp;
                    pid->Ki= Ki;
                    pid->Kd= Kd;
                    
                    pid->PrevError =pid->LastError = pid->Error =pid->SumError= pid->output =  0; 
                    pid->Integralmax = pid->outputmax  = Limit_value;
                }  







                #include "sys.h"

                    PID speedpid;
                    float Encoder_Speed =0;
                    float Target_val =500;  //目标1s的脉冲数
                    float Speed=0;//实际速度


                    int main()
                    {
                        Time2_Init(10000-1,7200-1); //定时器2用于定时 10000*7200/72 = 1s
                        Encoder_Init();  //定时器4的编码器
                        Motor_PWM_Init(7200-1,0); //定时器1，初始化pwm输出
                        PID_Init(&speedpid, 1.0, 0, 1.0, 7000);
                        
                        while(1)
                        {
                        
                        }
                    }

                    //获得电机的脉冲
                    int16_t Encoder_Get(void)
                    {
                        int16_t Temp;
                        Temp = TIM_GetCounter(TIM4); //获取编码器当前值
                        TIM_SetCounter(TIM4, 0);  //将编码器计数器清0
                        return Temp;
                    }

                    //设置pwm
                    void Set_Pwm(int motor_pwm)
                    {
                        TIM_SetCompare4(TIM1, motor_pwm);
                    }

                    void MotorControl(void)
                    {
                        Encoder_Speed = Encoder_Get();//1.获取电机1s的脉冲数。即1s获取的脉冲数。即速度。
                        Speed=PID_Incremental_Calc(&speedpid,Target_val ,Encoder_Speed);//2.输入增量式PID计算
                        Set_Pwm(Speed);  //3.PWM输出给电机
                        //set_computer_value(SEND_FACT_CMD, CURVES_CH2, &Encoder_Speed, 1);   /*4.给上位机通道2发送实际的电机速度值*/
                    }




                    void TIM2_IRQHandler(void)  //定时器中断函数，1s进一次中断
                    {
                        if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
                        {
                            MotorControl();
                            TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
                        }
                    }


        串级pid：
        位置环控制速度环控制电机，电机传输给位置环及速度环。
        代码：
            #include "stdio.h"

            PID  postion_pid;
            PID  speed_pid;

            float Encoder_Speed =0;
            float Target_val =500;  //目标总的脉冲数
            float Speed=0;//实际速度
            float Position =0;

            int main(void)
            {

                Time2_Init(10000-1,7200-1); //定时器2用于定时 10000*7200/72 = 1s，如果觉得时间太长可以缩短一些
                Encoder_Init();  //定时器4的编码器
                Motor_PWM_Init(7200-1,0); //定时器1，初始化pwm输出
                // 初始化PID控制器
                PID_Init(&postion_pid, 1.0, 0.1, 0.01, 300); // PID参数根据实际情况调整
                PID_Init(&speed_pid, 1.0, 0.1, 0.01, 300);  // PID参数根据实际情况调整
            
                while (1)
                {

                }
            }

            //获得电机的脉冲
            int16_t Encoder_Get(void)
            {
                int16_t Temp;
                Temp = TIM_GetCounter(TIM4); //获取编码器当前值
                TIM_SetCounter(TIM4, 0);  //将编码器计数器清0
                return Temp;
            }


            //设置pwm
            void Set_Pwm(int motor_pwm)
            {
                TIM_SetCompare4(TIM1, motor_pwm);
            }


            void MotorControl(void)
            {
                Encoder_Speed = Encoder_Get(); //1.获取电机1s的脉冲数。即1s获取的脉冲数。即速度
                Position +=Encoder_Speed ;  //累计实际脉冲数。与时间无关。即总路程
                
                Speed=PID_Position_Calc(&postion_pid, Target_val , Position);//2.输入位置式PID计算
                Speed=PID_Incremental_Calc(&speedpid,Speed, Encoder_Speed);//2.输入增量式PID计算
                Set_Pwm(Speed);  //3.PWM输出给电机
                //set_computer_value(SEND_FACT_CMD, CURVES_CH2, &Encoder_Speed, 1);   /*4.给上位机通道2发送实际的电机速度值*/
            }


            void TIM2_IRQHandler(void)  //定时器中断函数，1s进一次中断
            {
                if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
                {
                    MotorControl();
                    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
                }
            }

        调参：P：增加快速性，过大会引起震荡和超调，P单独作用会一直有静态误差。
            I：减少静态误差，过大会引起震荡。
            D：减小超调，过大会使响应速度变慢。



                        




滤波：
    why：
    传输可能会有抖动。消除噪声，防止d项过大。
    
    一阶滤波
        代码：
            //一阶低通滤波，alpha范围0~1
            y = alpha*x + (1-alpha)*last_y;
            last_y = y;
            //一阶互补滤波
            int firstOrderFilter(int newValue, int oldValue, float a)
            {
                return a * newValue + (1-a) * oldValue;
            }
            
            ADC_value=HAL_ADC_GetValue(&hadc1);			//获取ADC1的数值
            //主函数
            while(1){
                HAL_ADC_Start(&hadc1);						//开启ADC1，放置在while循环中
                Filtering_Value = firstOrderFilter(HAL_ADC_GetValue(&hadc1),ADC_value,0.3);    //滤波算法
                HAL_Delay(10);								//延迟函数，防止采样失效
                printf("ADC_value:%d\n", ADC_value);
            }



    中位值滤波：连续采样n次取中位值作有效值，对缓慢变化的效果佳，快速效果不佳；
        代码：//中值滤波算法
            int middleValueFilter(int N)
            {
                int value_buf[N];
                int i,j,k,temp;
                for( i = 0; i < N; ++i)
                {
                    value_buf[i] = HAL_ADC_GetValue(&hadc1);	
                            
                }
                for(j = 0 ; j < N-1; ++j)
                {
                    for(k = 0; k < N-j-1; ++k)
                    {
                        //从小到大排序，冒泡法排序
                        if(value_buf[k] > value_buf[k+1])
                        {
                            temp = value_buf[k];
                            value_buf[k] = value_buf[k+1];
                            value_buf[k+1] = temp;
                        }
                    }
                }
                    
                return value_buf[(N-1)/2];
            }

    算数平均：连续取N个采样值进行算术平均运算;
        //算术平均值滤波
        int averageFilter(int N)
        {
        int sum = 0;
        short i;
        for(i = 0; i < N; ++i)
        {
                sum += HAL_ADC_GetValue(&hadc1);	
        }
        return sum/N;
        }



    滑动平均滤波:每次采样到一个新数据放入队尾，并扔掉原来队首的一次数据。把队列中的N个数据进行算术平均运算
        //平滑均值滤波
        #define N 10
        int value_buf[N];
        int sum=0;
        int curNum=0;
        int moveAverageFilter()
        {
            if(curNum < N)
            {
                value_buf[curNum] = HAL_ADC_GetValue(&hadc1);
                sum += value_buf[curNum];
                    curNum++;
                return sum/curNum;
            }
            else
            {
                sum -= sum/N;
                sum += HAL_ADC_GetValue(&hadc1);
                return sum/N;
            }
        }

        限幅平均滤波:每次采样到的新数据先进行限幅处理再送入队列进行递推平均滤波处理
        //限幅平均滤波
        #define A 50        //限制幅度阈值
        #define M 12
        int data[M];
        int First_flag=0;
        int LAverageFilter()
        {
        int i;
        int temp,sum,flag=0;
        data[0]=HAL_ADC_GetValue(&hadc1);
            for(i=1;i<M;i++)
            {
                temp=HAL_ADC_GetValue(&hadc1);
                if((temp-data[i-1])>A||((data[i-1]-temp)>A))
                {
                i--;flag++;
                }
                else
                {
                    data[i]=temp;
                }
            }
        for(i=0;i<M;i++)
        {
            sum+=data[i];
        } 
        return  sum/M;
        }














遇到的问题及解答：
# GM6020 / STM32H723 开发问答总结

> 依据：本次会话中逐条讨论的问题与结论
> 平台：STM32H723VGTx + CubeMX/MDK + GM6020（CAN 控制）
> 体例：每节先附**你提问时的原始代码**，再给结论与修法

---

## 一、ADC 滤波算法

### Q1 一阶互补滤波里 `ADC_value` 更新了吗？

**你问的代码：**

```c
//一阶互补滤波
int firstOrderFilter(int newValue, int oldValue, float a)
{
	return a * newValue + (1-a) * oldValue;
}

ADC_value=HAL_ADC_GetValue(&hadc1);			//获取ADC1的数值
//主函数
while(1){
    HAL_ADC_Start(&hadc1);						//开启ADC1，放置在while循环中
    Filtering_Value = firstOrderFilter(HAL_ADC_GetValue(&hadc1),ADC_value,0.3);    //滤波算法
	HAL_Delay(10);								//延迟函数，防止采样失效
	printf("ADC_value:%d\n", ADC_value);
}
```

**结论：没有更新。**

- `ADC_value` 只在循环外赋值一次，循环内从不更新，`printf` 永远打印同一个值；
- `oldValue` 永远是那个初值，**没有形成递归滤波**。

**修法：**

```c
float firstOrderFilter(float newValue, float oldValue, float a)
{
    return a * newValue + (1.0f - a) * oldValue;
}

HAL_ADC_Start(&hadc1);
HAL_ADC_PollForConversion(&hadc1, 10);
float y = (float)HAL_ADC_GetValue(&hadc1);   /* 首次采样做初值 */

while (1) {
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
        int raw = (int)HAL_ADC_GetValue(&hadc1);
        y = firstOrderFilter((float)raw, y, 0.3f);   /* y 回灌为 oldValue */
    }
    HAL_Delay(10);
}
```

另外 `HAL_ADC_Start()` 之后必须 `HAL_ADC_PollForConversion()` 再 `GetValue()`，否则读到的是上次/无效值。

---

### Q2 滑动平均里 `sum -= sum/N` 为什么要减平均值？

**你问的代码：**

```c
//平滑均值滤波
#define N 10
int value_buf[N];
int sum=0;
int curNum=0;
int moveAverageFilter()
{
    if(curNum < N)
    {
        value_buf[curNum] = HAL_ADC_GetValue(&hadc1);
        sum += value_buf[curNum];
			  curNum++;
        return sum/curNum;
    }
    else
    {
        sum -= sum/N;
        sum += HAL_ADC_GetValue(&hadc1);
        return sum/N;
    }
}
```

**结论：** 因为没有环形索引，`curNum` 到 N 后不再递增，拿不到"最老的那个采样值"，于是用"窗口均值"近似它。

它实际实现的是 **α = 1/N 的指数加权平均（EMA）**，不是滑动平均：

```
y[n] = (1 - 1/N)·y[n-1] + (1/N)·x[n]
```

区别：真滑动平均里尖峰 N 个采样后彻底消失；这个写法按 `(1-1/N)^k` 指数衰减，永远不为 0。

**真滑动平均：**

```c
#define N 10
static int value_buf[N];
static int32_t sum = 0;
static uint32_t idx = 0, filled = 0;

int moveAverageFilter(void)
{
    int newValue = HAL_ADC_GetValue(&hadc1);

    if (filled < N) {
        value_buf[idx] = newValue;
        sum += newValue;
        filled++;
    } else {
        sum -= value_buf[idx];      /* 减真正最老的值 */
        value_buf[idx] = newValue;
        sum += newValue;
    }

    if (++idx >= N) idx = 0;
    return (int)(sum / filled);
}
```

---

### Q3 这个限幅判断是在干嘛？

**你问的代码：**

```c
if((temp-data[i-1])>A||((data[i-1]-temp)>A))
```

**结论：** 等价于 `|temp - data[i-1]| > A`。

一次减法只能看一个方向，两次减法覆盖"突增"和"突降"，同时避开了 `abs()`。

**两个坑：**

1. `i` 必须从 1 开始，否则 `data[-1]` 越界；
2. 如果是 `uint16_t`，`temp - prev` 回绕成 6 万多，**必须转 `int32_t`**：

```c
if ((int32_t)temp - (int32_t)data[i-1] > A ||
    (int32_t)data[i-1] - (int32_t)temp > A)
```

---

### Q4 限幅平均滤波里的 `flag` 是干什么的？

**你问的代码：**

```c
//限幅平均滤波
#define A 50        //限制幅度阈值
#define M 12
int data[M];
int First_flag=0;
int LAverageFilter()
{
  int i;
  int temp,sum,flag=0;
  data[0]=HAL_ADC_GetValue(&hadc1);
	for(i=1;i<M;i++)
	{
		temp=HAL_ADC_GetValue(&hadc1);
		if((temp-data[i-1])>A||((data[i-1]-temp)>A))
		{
		  i--;flag++;
		}
		else
		{
			data[i]=temp;
		}
	}
  for(i=0;i<M;i++)
  {
    sum+=data[i];
  } 
  return  sum/M;
}
```

**结论：`flag` 什么都没干**——只被 `++`，从未被读取。

`i--` 后 `for` 的 `i++` 立刻加回来，`i` 原地不动；如果信号持续超限（阶跃、断线、ADC 故障），**函数永不返回，`main` 卡死**。`flag` 本该是逃生计数器，但判断没写。

另外 `sum` 是局部变量却**没有初始化**，累加的是垃圾值。

**修法（推荐：不重采，时间确定）：**

```c
int LAverageFilter(void)
{
    int i, temp, sum = 0;

    data[0] = HAL_ADC_GetValue(&hadc1);
    for (i = 1; i < M; i++) {
        temp = HAL_ADC_GetValue(&hadc1);
        if ((temp - data[i-1] > A) || (data[i-1] - temp > A))
            data[i] = data[i-1];      /* 丢弃本次，复制上次 */
        else
            data[i] = temp;
    }
    for (i = 0; i < M; i++) sum += data[i];
    return sum / M;
}
```

---

### Q5 卡尔曼滤波

**你问的代码：** 仅提问，未附代码。

**结论：**

```
预测：x⁻ = x,  P⁻ = P + Q
更新：K = P⁻/(P⁻+R),  x += K·(z-x),  P = (1-K)·P⁻
```

`Q` 过程噪声、`R` 测量噪声。对平稳直流信号，**稳态等价于一阶低通**：经典参数 `Q=0.018, R=0.542` 的稳态增益 `K∞ ≈ 0.166`，就是 α=0.166 的低通。

真正价值在"K 自适应"和"能同时估计变化率"，常规直流采集用"限幅+平均"就够。

```c
typedef struct {
    float Q, R, P, x;
    uint8_t inited;
} kalman1d_t;

float kalman1d_update(kalman1d_t *kf, float z)
{
    if (!kf->inited) { kf->x = z; kf->inited = 1; return z; }

    float P_mid = kf->P + kf->Q;
    float K     = P_mid / (P_mid + kf->R);
    kf->x += K * (z - kf->x);
    kf->P  = (1.0f - K) * P_mid;
    return kf->x;
}
```

---

## 二、库与时钟

### Q6 HAL 库和标准库能同时存在吗？

**提问：** 无代码。

**结论：磁盘上能共存，同时编译不行。**

必然冲突的三个符号：`SystemInit()`、`SysTick_Handler()`、`__Vectors`（向量表）。此外两套设备头文件（`stm32f10x.h` 与 `stm32f1xx.h`）互斥，同一 .c 里 include 会重定义外设结构体。

> HAL + **LL** 可以混用（官方支持），但 **LL ≠ 标准库**。

---

### Q7 TIM 挂载在哪个时钟上？

**提问：** 无代码。

**结论：** 挂 **APB1 / APB2**，但驱动计数器的是"APB 时钟的 2 倍"：

```
APB 分频 = 1  →  TIMxCLK = PCLK
APB 分频 > 1  →  TIMxCLK = 2 × PCLK
```

H723 @550 MHz（APB1/APB2 ÷4 = 137.5 MHz）时，**TIMxCLK = 275 MHz**。

| 总线 | 定时器 |
|---|---|
| APB1 | TIM2/3/4/5/6/7/12/13/14 |
| APB2 | TIM1/8/15/16/17/23/24 |

---

### Q8 编译报"结构没有字段 Instance"

**你问的代码（截图）：**

```c
int16_t Temp;
Temp = __HAL_TIM_GetCounter(TIM4);   // 获取编码器当前值
__HAL_TIM_SetCounter(TIM4, 0);       // 将编码器计数器清0
return Temp;

void Set_Pwm(int motor_pwm)
{
    __HAL_TIM_SetCompare(TIM1, motor_pwm);
}
```

**报错：** `结构 "<未命名>" 没有字段 "Instance" C/C++(136)`

**结论：** 宏展开是 `(__HANDLE__)->Instance->CNT`，要求参数是 **HAL 句柄** `TIM_HandleTypeDef *`；而 `TIM4` 是外设实例指针 `TIM_TypeDef *`，没有 `Instance` 这一层。

```c
Temp = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);   // ✅ 用句柄
__HAL_TIM_SET_COUNTER(&htim4, 0);

TIM4->CNT;                                        // ✅ 或直接读寄存器
```

另外 `__HAL_TIM_SetCompare` 需要三个参数：`(handle, channel, value)`。

---

### Q9 `TIM2_IRQHandler` 换成 HAL 写法

**你问的代码（标准库写法）：**

```c
void TIM2_IRQHandler(void)  
{
	if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
	{
		MotorControl();
		TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
	}
}
```

**结论：** HAL 里不要自己写 `TIM2_IRQHandler`，它由 CubeMX 生成在 `stm32h7xx_it.c`：

```c
void TIM2_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim2);     /* 判标志、清标志都在里面做 */
}
```

业务放到回调：

```c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) MotorControl();
}
```

还要：`HAL_TIM_Base_Start_IT(&htim2)` + CubeMX 勾 `TIM2 global interrupt`。只开中断不写 handler 会跳 `Default_Handler` 死机。

---

## 三、GM6020 电机控制

### Q10 GM6020 的 PWM 怎么设置？

**提问：** 无代码。

**结论：** GM6020 的 PWM 是**舵机式角度控制**（50 Hz、1~2 ms 脉宽），不是调速。

- 想做速度环/力矩环/闭环 → **必须走 CAN**；
- PWM 模式下**没有编码器反馈**，拿不到角度、转速、温度。

H723 上配 PWM：PSC 让计数为 1 µs（275 MHz → PSC=274），ARR 决定频率。

```c
void Servo_SetPulseUs(uint16_t us)
{
    if (us < 500)  us = 500;
    if (us > 2500) us = 2500;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, us);   /* CCR 单位就是 µs */
}
```

---

### Q11 CAN 能直接驱动吗？一定要 AIN1/AIN2 吗？

**你问的代码：**

```c
HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
```

**结论：CAN 可以，AIN1/AIN2 完全不需要。**

GM6020 内部集成驱动器：

```
STM32 ──CAN 指令──► GM6020 内部 FOC ──► 三相绕组
        └──24V 电源──────────────────┘
```

CAN 只是"指令接口"，不供电；AIN1/AIN2 是外接 H 桥（TB6612/L298N）的方向脚，属于另一类电机。

---


### Q13 为什么编码器和 PWM 都不需要了？

**提问：** 无代码。

**结论：**

| | 普通直流电机 | GM6020 |
|---|---|---|
| 驱动电路 | 外接 H 桥 | **电机内部** |
| 控制量 | PWM 占空比 | CAN 报文（±30000） |
| 方向 | AIN1/AIN2 | 报文正负 |
| 反馈 | 外接编码器 → TIM | CAN 0x205 |

GM6020 的编码器在电机内部，数据经 CAN 的 0x205 反馈帧送出；PWM 由内部驱动器自己产生。所以 TIM1（PWM）和 TIM4（编码器）这两路都是给外接电机准备的，用 GM6020 时是死代码。

---

## 四、定时器配置

### Q14 编码器 TIM 怎么配置（CubeMX）

**提问：** 无代码。

| 参数 | 值 |
|---|---|
| Combined Channels | **Encoder Mode** |
| Encoder Mode | **Encoder Mode TI1 and TI2**（4 倍频） |
| Prescaler | **0**（编码器模式下 PSC 会分频脉冲） |
| Counter Period | **65535**（16 位用满量程） |
| IC1/IC2 Filter | 0~15，线长加噪大就调大 |
| GPIO | AF Push-Pull + **Pull-up** |

```c
HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

static uint16_t last;
uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
int16_t  delta = (int16_t)(now - last);
last = now;
```

---

### Q15 PWM 配置（H723）

**提问：** 无代码。

目标是"1 个计数 = 1 µs"：`PSC = TIMxCLK / 1 MHz - 1`

| 用途 | PSC | ARR | 结果 |
|---|---|---|---|
| 舵机（50 Hz） | 274 | 19999 | 50 Hz |
| 直流电机（20 kHz） | 54 | 249 | 20 kHz |

⚠️ TIM1/TIM8 是高级定时器，`HAL_TIM_PWM_Start` 会自动开 MOE；用通用定时器（TIM3/4）则无此问题。

---

## 五、PID 实现





### Q18 `enc` 是什么？`int16_t diff` 在干嘛？



```c
/* 把 ±1/2 圈以外的跳变折回来 */
    if (diff >  GM6020_HALF_REV) diff -= GM6020_CNT_PER_REV;
    if (diff < -GM6020_HALF_REV) diff += GM6020_CNT_PER_REV;
```

**这段在干嘛：** 在圆周上选"近的那条路"。两次采样之间转不到半圈，超过半圈的差值一定是过零造成的，按整圈折回：

```c
int32_t diff = raw - last;
if (diff >  4096) diff -= 8192;   /* 正向过零：-8191 → +1 */
if (diff < -4096) diff += 8192;   /* 反向过零：+8191 → -1 */
```

完整的解卷绕：

```c
typedef struct {
    int32_t  total;
    uint16_t last_raw;
    uint8_t  inited;
} Enc_t;

static Enc_t enc;

void Enc_Update(uint16_t raw)
{
    if (!enc.inited) { enc.last_raw = raw; enc.inited = 1; return; }

    int32_t diff = (int32_t)raw - (int32_t)enc.last_raw;
    if (diff >  4096) diff -= 8192;
    if (diff < -4096) diff += 8192;

    enc.total   += diff;
    enc.last_raw = raw;
}
```

---

### Q19 PID 初始化参数有什么说法？

**你问的代码：**

```c
PID_Init(&pid_speed, 50.0f, 0.0005f, 0.0f, 30000.0f);
PID_Init(&pid_angle,  2.0f, 0.0f,    200.0f, 200.0f);
```

**结论：参数是"输出 ÷ 误差"的比值，量纲决定数量级。**

| 环 | 误差单位 | 输出单位 | Kp 单位 |
|---|---|---|---|
| 速度环 | rpm | 电压（±30000） | 电压/rpm |
| 角度环 | 度 | rpm | rpm/度 |

- `Ti = Kp / Ki` —— 积分时间，越小积分越猛（当前 Ti≈25 s，太慢）；
- `Td = Kd / Kp` —— 微分时间，一般 0.01~0.1 s（当前 Td≈0.025 s，合理）；
- **输出限幅** = 执行器物理上限；
- **积分限幅** ≈ 输出限幅的 10~30%（绑成同一个值会导致积分饱和）。

调参顺序：速度环 `Kp → Ki`，角度环 `Kp → Kd`，**先内环后外环**。

---



## 六、工程审查记录

### Q21 帮我看看工程代码有什么问题（多轮审查）

**审查的代码（关键片段）：**

```c
/* ① 三个定时器都没启动 */
FDCAN_Filter_Init(&hfdcan1);
FDCAN_Start(&hfdcan1);
PID_Init(&postion_pid, 1.0, 0, 1.0, 7000);
/* 缺 HAL_TIM_Encoder_Start / HAL_TIM_PWM_Start / HAL_TIM_Base_Start_IT */

/* ② 编码器配置错 */
htim4.Init.Prescaler = 274;                  /* 应 0 */
htim4.Init.Period    = 9999;                 /* 应 65535 */
sConfig.EncoderMode  = TIM_ENCODERMODE_TI1;  /* 应 TI12 */

/* ③ PID 输出直接写 CCR，无方向、无缩放 */
void Set_Pwm(int motor_pwm)
{
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, motor_pwm);
}

/* ④ 参数装反、限幅太小 */
PID_Init(&pid_angle, 50.0f, 2.0f, 0.0f, 500.0f);
PID_Init(&pid_speed, 2.0f, 0.0f, 0.05f, 50.0f);   /* 限幅 50/30000 = 0.17% */

/* ⑤ tx 未清零 */
uint8_t tx[8];
tx[0] = 0x27;
tx[1] = 0x10;
```


**当前可编译版本的核心结构：**

```c
static void MotorControl(void)
{
    Enc_Update((uint16_t)GM6020.angle);

    float angle_deg = (float)enc.total * 360.0f / 8192.0f;
    g_angle_deg = LPF_Update(&lpf_angle, angle_deg);
    g_speed_rpm = LPF_Update(&lpf_speed, (float)GM6020.speed);

    float volt;
    if (g_mode == 0) {
        volt = PID_Position_Calc(&pid_speed, g_target_speed, g_speed_rpm);
    } else {
        float sp = PID_Position_Calc(&pid_angle, g_target_angle, g_angle_deg);
        volt = PID_Position_Calc(&pid_speed, sp, g_speed_rpm);
    }

    GM6020_SetVoltage((int32_t)volt);
}
```

---

