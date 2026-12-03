/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fdcan.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include"string.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
 struct data
{
  uint16_t id;
  uint8_t rx_data[8];
  uint16_t angle;
  int16_t speed;
  int16_t current;
  uint8_t temperature;
};
struct data rx_6020_feedback_t;

typedef struct pid_struct_t
{
  float kp;
  float ki;
  float kd;
  float i_max;
  float out_max;
  
  float ref;//mubiao
  float fdb;//fankui
  float error[2];

  float p_out;
  float i_out;
  float d_out;
  float output;

}pid_struct_t;
pid_struct_t angle_t;
pid_struct_t speed_t;

float target_angle=0.0f;
float target_speed=0.0f;
float angle_err=0.0f;
float angle_d=0.0f;
float speed_d=0.0f;
float angle_fil_d=0.0f;
float speed_fil_d=0.0f;
float speed_ref=0.0f;
float ff = 0.0f;
float alpha=0.0f;

volatile uint32_t tick=0;
uint32_t send_cnt = 0;
HAL_StatusTypeDef tx_ret;
uint32_t tx_err_cnt = 0;
uint8_t angle_synced = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Parse_6020(uint16_t id,uint8_t*data)
{
  rx_6020_feedback_t.id=id;
  memcpy(rx_6020_feedback_t.rx_data,data,8);

  rx_6020_feedback_t.angle=(rx_6020_feedback_t.rx_data[0]<<8|rx_6020_feedback_t.rx_data[1]);
  rx_6020_feedback_t.speed=(rx_6020_feedback_t.rx_data[2]<<8|rx_6020_feedback_t.rx_data[3]);
  rx_6020_feedback_t.current=(rx_6020_feedback_t.rx_data[4]<<8|rx_6020_feedback_t.rx_data[5]);
  rx_6020_feedback_t.temperature=(rx_6020_feedback_t.rx_data[6]);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef*hfdcan, uint32_t RxFifo0ITs)
{
	if((RxFifo0ITs&FDCAN_IT_RX_FIFO0_NEW_MESSAGE)!=RESET)
	{
		FDCAN_RxHeaderTypeDef RxHeader;
		uint8_t Rxdata[8];
			if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&RxHeader,Rxdata)==HAL_OK)
			{
				if(
					RxHeader.IdType==FDCAN_STANDARD_ID&&
					RxHeader.DataLength==FDCAN_DLC_BYTES_8)
				{
					 Parse_6020(RxHeader.Identifier,Rxdata);
				}
				
			}
	}
	
}

int test1=0;
void set_GM6020_current(FDCAN_HandleTypeDef*hfdcan1,int16_t v1)
{
  FDCAN_TxHeaderTypeDef TxHeader;
  uint8_t Txdata[8]={0};

  TxHeader.Identifier=0x1FE;
  TxHeader.IdType=FDCAN_STANDARD_ID;
  TxHeader.TxFrameType=FDCAN_DATA_FRAME;
  TxHeader.DataLength=FDCAN_DLC_BYTES_8;
  TxHeader.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
  TxHeader.BitRateSwitch=FDCAN_BRS_OFF;
  TxHeader.FDFormat=FDCAN_CLASSIC_CAN;
  TxHeader.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker=0;
  
  Txdata[0]=((uint16_t)v1>>8);
  Txdata[1]=((uint16_t)v1)&(0xFF);
  test1 = v1;

  

  tx_ret = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan1, &TxHeader, Txdata);
send_cnt++;
if (tx_ret != HAL_OK) tx_err_cnt++;


}
float lpf(float x, float *y_prev, float alpha)
{
    *y_prev = alpha * x + (1.0f - alpha) * (*y_prev);
    return *y_prev;
}
void pid_init(pid_struct_t*pid,float kp,float ki,float kd,float i_max,float out_max)
{
   memset(pid, 0, sizeof(*pid));
   
  pid->kp=kp;
  pid->ki=ki;
  pid->kd=kd;
  pid->i_max=i_max;
  pid->out_max=out_max;
}
float pid_calc(pid_struct_t*pid,float ref,float fdb)
{
  pid->ref=ref;
  pid->fdb=fdb;
  pid->error[1]=pid->error[0];
  pid->error[0]=pid->ref-pid->fdb;

  pid->p_out=pid->kp*pid->error[0];
  pid->i_out+=pid->ki*pid->error[0];
  pid->d_out=pid->kd*(pid->error[0]-pid->error[1]);

  if(pid->i_out>pid->i_max) pid->i_out=pid->i_max;
  if(pid->i_out<-pid->i_max) pid->i_out=-pid->i_max;

  pid->output=pid->p_out+pid->i_out+pid->d_out;

  if(pid->output>pid->out_max) pid->output=pid->out_max;
  if(pid->output<-pid->out_max) pid->output=-pid->out_max;

  return pid->output;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */
FDCAN_FilterTypeDef sFilterConfig;

sFilterConfig.IdType=FDCAN_STANDARD_ID;
sFilterConfig.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
sFilterConfig.FilterIndex=0;
sFilterConfig.FilterType=FDCAN_FILTER_MASK;
sFilterConfig.FilterID1=0;
sFilterConfig.FilterID2=0;

if(HAL_FDCAN_ConfigFilter(&hfdcan1,&sFilterConfig)!=HAL_OK)
{
  Error_Handler();
}
if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK)
{
  Error_Handler();
}
if(HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0)!=HAL_OK)
{
  Error_Handler();
}
if(HAL_FDCAN_Start(&hfdcan1))
{
  Error_Handler();
}
 pid_init(&angle_t,2,0,0,0,320);
 pid_init(&speed_t,4,0,0,8000,8000);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if(HAL_GetTick()-tick>=1)
    {
      tick=HAL_GetTick();
      
      angle_fil_d=lpf((float)rx_6020_feedback_t.angle, &angle_fil_d,0.1);
      speed_fil_d=lpf((float)rx_6020_feedback_t.speed, &speed_fil_d,alpha);

     /* if(angle_synced == 0 && rx_6020_feedback_t.id == 0x205)
    {
    target_angle = (float)rx_6020_feedback_t.angle;   
    angle_synced = 1;
    }

      angle_err=target_angle-angle_fil_d;
      if (angle_err >  4096.0f) angle_err -= 8192.0f;
      if (angle_err < -4096.0f) angle_err += 8192.0f;
      speed_ref=pid_calc(&angle_t,angle_err,0);*/

      pid_calc(&speed_t,target_speed,speed_fil_d);
    

if (fabsf(speed_fil_d) > 10.0f)         
{
    ff = 300.0f * ((speed_fil_d > 0.0f) ? 1.0f : -1.0f);
}
else if (fabsf(target_speed) > 1.0f)    
{
    ff = 500.0f * ((target_speed > 0.0f) ? 1.0f : -1.0f);
}



      
      set_GM6020_current(&hfdcan1,speed_t.output);

    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
