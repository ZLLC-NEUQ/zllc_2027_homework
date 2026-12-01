#include "gm6020.h"
#include "fdcan.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

volatile gm6020_t gmotor[GM6020_NUM];

//原来不能使用c++写法吗？
static uint16_t be_u16(const uint8_t *p)
{
    return (uint16_t)((p[0] << 8)|p[1]);//大端解包

}
static int16_t be_s16(const uint8_t *p)
{
    return (int16_t)(be_u16(p));//有符号大端序解包
}

//配置；启动+滤波器+中断
int motor_6020_init(void)
{
    FDCAN_FilterTypeDef f;

    memset(&f,0,sizeof(f));
    f.IdType = FDCAN_STANDARD_ID;
    f.FilterIndex=0;
    f.FilterType=FDCAN_FILTER_RANGE;
    f.FilterID1=GM6020_FB_MIN;
    f.FilterID2=GM6020_FB_MAX;
    f.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;

    if(HAL_FDCAN_ConfigFilter(&hfdcan1,&f)!=HAL_OK) return -1;
    if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_REJECT,FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK) 
    return -1;
    if(HAL_FDCAN_Start(&hfdcan1)!=HAL_OK) return -1;
    if(HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0)!=HAL_OK)
    return -1;
    return 0;
}
//电压发送指令
void motor_6020_send(const int16_t vol[4])
{
    FDCAN_TxHeaderTypeDef header;
    uint8_t data[8];
    uint8_t i;

    header.Identifier = GM6020_CTRL_ID_1_4;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType =FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_8;
    header.FDFormat = FDCAN_CLASSIC_CAN;//通信模式使用经典CAN
    header.MessageMarker=0;
    header.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    header.BitRateSwitch=FDCAN_BRS_OFF;//这一个的意思呢

    for(i=0;i<4;i++)
    {
        data[i*2U]=(uint8_t)(uint16_t)(vol[i]>>8);
        data[i*2U+1U] = (uint8_t)(uint16_t)(vol[i]&0xFFU);//16位无符号数转换成8位无符号数,打包发送
    }

    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&header,data);

}

//接受回调函数 
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[8];    
    uint8_t idx;

    if((RxFifo0ITs&FDCAN_IT_RX_FIFO0_NEW_MESSAGE)==0U) return;
    if (hfdcan->Instance!=FDCAN1) return;//检测是不是fdcan1

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan,FDCAN_RX_FIFO0)>0U)
    {
        if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&rx,data)!=HAL_OK) break;
        if (rx.IdType != FDCAN_STANDARD_ID) continue;
        if (rx.RxFrameType!= FDCAN_DATA_FRAME) continue;
        if(rx.DataLength!=FDCAN_DLC_BYTES_8) continue;
        if(rx.Identifier<GM6020_FB_MIN||rx.Identifier>GM6020_FB_MAX) continue;

        idx=rx.Identifier-GM6020_FB_BASE;
        if(idx>=GM6020_NUM) continue;

        {
            uint16_t ang =be_u16(&data[0]);
            int16_t spd=be_s16(&data[2]);
            int16_t cur=be_s16(&data[4]);
            uint8_t tmp=data[6];//直接读，不用转
            
            gmotor[idx].angle=ang;
            gmotor[idx].speed=spd;
            gmotor[idx].torque=cur;
            gmotor[idx].temperature=tmp;
            gmotor[idx].isonline=1U;
            gmotor[idx].last_tick=HAL_GetTick();
            gmotor[idx].rx_count++;

        }
    }
}

//轮询自动检测状态

void motor_6020_poll(void)
{
    uint32_t i;
    uint32_t now=HAL_GetTick();

    for(i=0;i<GM6020_NUM;i++)
    {
            if(gmotor[i].isonline&&(now-gmotor[i].last_tick>200U))//轮询更新状态
            {
                gmotor[i].isonline=0U;
            }
    }
}