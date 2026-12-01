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
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
extern FDCAN_HandleTypeDef hfdcan1;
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


//------------------------------CAN--------------------------------------------



typedef struct {
  int16_t voltage;
  int16_t angle;
  int16_t speed;
  int16_t current;
  int16_t tempereture;

}GM6020_struct;
GM6020_struct GM6020;
//掩码模式过滤器
static void FDCAN_Filter_Init(FDCAN_HandleTypeDef *h)
{
    FDCAN_FilterTypeDef f = {0};
    f.IdType = FDCAN_STANDARD_ID;
    f.FilterIndex = 0;
    f.FilterType = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1 = 0x200;      
    f.FilterID2 = 0x7F0;      
    HAL_FDCAN_ConfigFilter(h, &f);

    HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
}
void FDCAN_Start(FDCAN_HandleTypeDef *h)
{
    HAL_FDCAN_Start(h);
    HAL_FDCAN_ActivateNotification(h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}
uint8_t FDCAN_SendStd(FDCAN_HandleTypeDef *h, uint16_t id, uint8_t *data)
{
    FDCAN_TxHeaderTypeDef tx = {0};
    tx.Identifier = id;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;          
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker = 0;

    if (HAL_FDCAN_GetTxFifoFreeLevel(h) == 0) return 2;
    return (HAL_FDCAN_AddMessageToTxFifoQ(h, &tx, data) == HAL_OK) ? 0 : 3;
}



//-----------------------------------PID-----------------------------------





typedef struct PID
{
  float Kp,Ki,Kd;
  float  PrevError ;          
	float  LastError;          
	float  Error;            
	float  DError;            
	float  SumError;           
		
	float  output;
		
	float  Integralmax;      
	float  outputmax;        
}PID;
float abs_limit(float value, float ABS_MAX)   
{
	if(value > ABS_MAX)
		value = ABS_MAX;

	if(value< -ABS_MAX)
		value = -ABS_MAX;
	return value;
}
float PID_Position_Calc(PID *pid, float Target_val, float Actual_val)  //位置式PID
{   

	pid->Error = Target_val - Actual_val;      
	pid->SumError += pid->Error;                 
	pid->DError = pid->Error - pid->LastError;   

	pid->output =   pid->Kp* pid->Error +        
					abs_limit( pid->Ki* pid->SumError, pid->Integralmax ) +   
					pid->Kd* pid->DError ;  
								
  pid->LastError = pid->Error; 
   
  
	if(pid->output > pid->outputmax )  pid->output = pid->outputmax; 
	if(pid->output < - pid->outputmax )  pid->output = -pid->outputmax;
	
	return pid->output ;   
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
PID postion_pid;
PID pid_speed;
PID pid_angle;


//---------------------------一阶滤波-----------------------------------


typedef struct {
    float y;          
    float alpha; 
    uint8_t inited;     
} LPF;
static LPF lpf_angle = { .alpha = 0.5f };    
static LPF lpf_speed = { .alpha = 0.3f };    
static float g_angle_deg = 0;
static float g_speed_rpm = 0;
float LPF_Update(LPF *f, float x)
{
  if (!f->inited) { f->y = x; f->inited = 1; return x; }   
    f->y = f->alpha * x + (1.0f - f->alpha) * f->y;
    return f->y;
}

#define GM6020_CNT_PER_REV   8192
#define GM6020_HALF_REV      4096

typedef struct {
    int32_t  total;       
    uint16_t last_raw;   
    uint8_t  inited;
} Enc_t;

static Enc_t enc;

void Enc_Update(uint16_t raw)
{
    if (!enc.inited) {                 /* 第一帧只记初值 */
        enc.last_raw = raw;
        enc.inited   = 1;
        return;
    }

    int32_t diff = (int32_t)raw - (int32_t)enc.last_raw;

    
    if (diff >  GM6020_HALF_REV) diff -= GM6020_CNT_PER_REV;
    if (diff < -GM6020_HALF_REV) diff += GM6020_CNT_PER_REV;

    enc.total   += diff;
    enc.last_raw = raw;
}
static uint8_t tx_volt[8] = {0};

/* 电流控制：范围 ±16384（约 ±3 A） */
#define GM6020_CUR_MAX   16384

static void GM6020_SetCurrent(int32_t cur)
{
    if (cur >  GM6020_CUR_MAX) cur =  GM6020_CUR_MAX;
    if (cur < -GM6020_CUR_MAX) cur = -GM6020_CUR_MAX;

    tx_volt[0] = (uint8_t)(cur >> 8);
    tx_volt[1] = (uint8_t)cur;

    FDCAN_SendStd(&hfdcan1, 0x1FE, tx_volt);
}

#define CTRL_DT   0.00025f        

float g_target_speed = 100;         
float g_target_angle = 0;         
uint8_t g_mode = 0;               

static void MotorControl(void)
{
    Enc_Update((uint16_t)GM6020.angle);

    float angle_deg = (float)enc.total * 360.0f / 8192.0f;
    g_angle_deg = LPF_Update(&lpf_angle, angle_deg);
    g_speed_rpm = LPF_Update(&lpf_speed, (float)GM6020.speed);

    float out;
    if (g_mode == 0) {
        out = PID_Position_Calc(&pid_speed, g_target_speed, g_speed_rpm);
    } else {
        float sp = PID_Position_Calc(&pid_angle, g_target_angle, g_angle_deg);
        out = PID_Position_Calc(&pid_speed, sp, g_speed_rpm);
    }

    GM6020_SetCurrent((int32_t)out);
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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  FDCAN_Filter_Init(&hfdcan1);
  FDCAN_Start(&hfdcan1);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);   
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);         
  HAL_TIM_Base_Start_IT(&htim2);                    
  uint32_t t = 0;
  uint8_t tx[8]={0};

  PID_Init(&postion_pid, 1.0, 0, 1.0, 7000);
  PID_Init(&pid_speed, 50.0f, 0.0005f, 0.0f, 16384.0f);   
  PID_Init(&pid_angle,  2.0f, 0.0f,    200.0f, 200.0f);   
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 17;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 1536;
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
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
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
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t d[8];

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, d) == HAL_OK)
        {
            if (rx.IdType == FDCAN_STANDARD_ID &&
                rx.Identifier >= 0x205 && rx.Identifier <= 0x20B)
            {
                GM6020.angle       = (int16_t)((d[0] << 8) | d[1]);
                GM6020.speed       = (int16_t)((d[2] << 8) | d[3]);
                GM6020.current     = (int16_t)((d[4] << 8) | d[5]);
                GM6020.tempereture = d[6];
            }
        }
    }
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)      
    {
        MotorControl();
    }
}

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
