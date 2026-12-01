#ifndef __GM6020_H__
#define __GM6020_H__

#include "main.h"
//与以前CAN同样的设置
#define  GM6020_FB_BASE     0x204U
#define GM6020_FB_MIN       0x205U
#define GM6020_FB_MAX       0x20BU
#define GM6020_CTRL_ID_1_4  0x1FFU//控制帧ID1-4
#define GM6020_CTRL_ID_5_7  0x2FFU///控制帧ID5-7
#define GM6020_NUM          8U
#define GM6020_VOLT_MAX     30000

typedef struct 
{
    uint8_t isonline;
    uint32_t angle;
    int16_t speed;
    int16_t torque;
    int16_t temperature;
    uint32_t last_tick;
    uint32_t rx_count;
}gm6020_t;

extern volatile gm6020_t gmotor[GM6020_NUM];//定义了电机的个数

int motor_6020_init(void);//初始化函数
void motor_6020_send(const int16_t volt[4]);//发送的函数，打包控制数据
void motor_6020_poll(void);//主周期循环调用检查

#endif 