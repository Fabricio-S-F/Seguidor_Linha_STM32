/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */


uint16_t valor_AD_S1_BV = 2750;
uint16_t valor_AD_S2_BV = 2550;
uint16_t valor_AD_S3_BV = 2800;
uint16_t valor_AD_S4_BV = 3050;
uint16_t valor_AD_S5_BV = 2950;
uint16_t valor_AD_VP = 3300;

uint16_t angulo = 1800;
uint16_t leituraSensorGarra = 0;
uint16_t leituraSensorS1 = 0;
uint16_t leituraSensorS2 = 0;
uint16_t leituraSensorS3 = 0;
uint16_t leituraSensorS4 = 0;
uint16_t leituraSensorS5 = 0;
int memoria = 0;
volatile float sensor_dist = 400;

float distancia = 400;
int Obs = 0;
int Resgatar = 0;
int Resgatando = 0;

int velEsq = 0;
int velDir = 0;


uint32_t tempoSemLinha = 0;

/* PID */

float Kp = 60;  // proporcional
float Ki = 10;  // integral
float Kd = 4;   // derivativo

int velocidadeBase = 60;

float ultimoErroValido = 0.0f;

/* Variáveis PID */
float erro = 0;
float erroAnterior = 0;
float integral = 0;
unsigned long tempoAnterior = 0;
unsigned long tempoAtual = 0;

float deltaT = 0;

int Delay_1 = 1000;
int Delay_3 = 1200;
int Delay_5 = 1000;
int Delay_7 = 3000;
int Delay_9 = 500;

uint32_t IC_Rising = 0;
uint32_t IC_Falling = 0;
float time_us = 0;


int count_TRIG = 0;

/* Estados do robô */
typedef enum {
    SEGUINDO_LINHA,
    DESVIANDO_OBJETO,
    SEM_LINHA,
    GIRO_ESQUERDA,
    GIRO_DIREITA,
    RESGATE,
    RESGATE_REALIZADO,
} EstadoRobo;
EstadoRobo estadoAtual = SEGUINDO_LINHA;


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
static void ler_ADCs(uint32_t channel);
void DWT_Init(void);
void DWT_Delay_us(uint32_t us);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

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
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_2);
HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_3);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  ler_sensores();  // Atualiza leituras
	  HCSR04_Trigger();
	  	  	  //float distancia = sensor_distancia();

	  	  	  switch (estadoAtual) {

	  	  	     // ------------------- SEGUINDO LINHA -------------------
	  	  	     case SEGUINDO_LINHA:
	  	  	       seguirLinhaPID();
	  	  	       //Detecção de obstáculo
	  	  	       if (distancia < 20 && Obs == 0) {
	  	  	         Frear();
	  	  	         HAL_Delay(500);
	  	  	         integral = 0;
	  	  	         erroAnterior = 0;
	  	  	         estadoAtual = DESVIANDO_OBJETO;
	  	  	       }

	  	  	       //Falha de linha
	  	  	       else if (leituraSensorS1 < valor_AD_S1_BV && leituraSensorS2 < valor_AD_S2_BV && leituraSensorS3 < valor_AD_S3_BV && leituraSensorS4 < valor_AD_S4_BV && leituraSensorS5 < valor_AD_S5_BV) {
	  	  	         HAL_Delay(200);
	  	  	         ler_sensores();
	  	  	         if (leituraSensorS1 < valor_AD_S1_BV && leituraSensorS2 < valor_AD_S2_BV && leituraSensorS3 < valor_AD_S3_BV && leituraSensorS4 < valor_AD_S4_BV && leituraSensorS5 < valor_AD_S5_BV) {
	  	  	           integral = 0;
	  	  	           erroAnterior = 0;
	  	  	           estadoAtual = SEM_LINHA;
	  	  	         }
	  	  	       }

	  	  	       //Detecção da área de resgate
	  	  	       else if (leituraSensorS1 > valor_AD_VP && leituraSensorS2 > valor_AD_VP && leituraSensorS3 > valor_AD_VP && leituraSensorS4 > valor_AD_VP && leituraSensorS5 > valor_AD_VP) {
	  	  	    	 HAL_Delay(180);
	  	  	         ler_sensores();
	  	  	         if (leituraSensorS1 > valor_AD_VP && leituraSensorS2 > valor_AD_VP && leituraSensorS3 > valor_AD_VP && leituraSensorS4 > valor_AD_VP && leituraSensorS5 > valor_AD_VP) {
	  	  	           if (Resgatando == 0) {
	  	  	             Resgatar = 1;
	  	  	             integral = 0;
	  	  	             erroAnterior = 0;
	  	  	           } else if (Resgatando == 1) {
	  	  	             integral = 0;
	  	  	             erroAnterior = 0;
	  	  	             estadoAtual = RESGATE_REALIZADO;
	  	  	           }
	  	  	         }
	  	  	       }

	  	  	       //Giro esquerda
	  	  	       else if (leituraSensorS1 > valor_AD_VP && leituraSensorS3 > valor_AD_VP && leituraSensorS5 > valor_AD_VP) {
	  	  	         integral = 0;
	  	  	         erroAnterior = 0;
	  	  	         estadoAtual = GIRO_ESQUERDA;
	  	  	       }

	  	  	       //Giro direita
	  	  	       else if (leituraSensorS1 > valor_AD_VP && leituraSensorS2 > valor_AD_VP && leituraSensorS4 > valor_AD_VP) {
	  	  	         integral = 0;
	  	  	         erroAnterior = 0;
	  	  	         estadoAtual = GIRO_DIREITA;
	  	  	       }

	  	  	       //Detecção de obstáculo na área de resgate
	  	  	       else if (Resgatando == 0){
	  	  	 		  if (distancia < 10 && Resgatar == 1) {
	  	  	 			integral = 0;
	  	  	 			erroAnterior = 0;
	  	  	 			estadoAtual = RESGATE;
	  	  	 		  }
	  	  	       }

	  	  	       break;

	  	  	     //DESVIANDO OBJETO
	  	  	     case DESVIANDO_OBJETO:
	  	  	       Obstaculo();
	  	  	       integral = 0;
	  	  	       erroAnterior = 0;
	  	  	       estadoAtual = SEGUINDO_LINHA;
	  	  	       break;

	  	  	     //SEM LINHA
	  	  	     case SEM_LINHA:
	  	  	       Falha_linha();
	  	  	       estadoAtual = SEGUINDO_LINHA;
	  	  	       break;

	  	  	     //GIRO ESQUERDA
	  	  	     case GIRO_ESQUERDA:
	  	  	       Girar_Esquerda();
	  	  	       mover_Frente();
	  	  	       HAL_Delay(150);
	  	  	       ler_sensores();
	  	  	       while (leituraSensorS1 < valor_AD_VP) {
	  	  	         Girar_Esquerda();
	  	  	         ler_sensores();
	  	  	       }
	  	  	       estadoAtual = SEGUINDO_LINHA;
	  	  	       break;

	  	  	     //GIRO DIREITA
	  	  	     case GIRO_DIREITA:
	  	  	       mover_Frente();
	  	  	       HAL_Delay(150);
	  	  	       Girar_Direita();
	  	  	       ler_sensores();
	  	  	       while (leituraSensorS1 < valor_AD_VP) {
	  	  	         Girar_Direita();
	  	  	         ler_sensores();
	  	  	       }
	  	  	       estadoAtual = SEGUINDO_LINHA;
	  	  	       break;


	  	  	     //RESGATE
	  	  	     case RESGATE:
	  	  	       RESGATAR_OBJETO();
	  	  	       estadoAtual = SEGUINDO_LINHA;
	  	  	       break;

	  	  	     //RESGATE REALIZADO
	  	  	     case RESGATE_REALIZADO:
	  	  	 		Frear();
	  	  	 		HAL_Delay(200);
	  	  	        angulo = 1800;
	  	  	        moverServo(angulo);
	  	  	        HAL_Delay(200);
	  	  	        mover_Tras();
	  	  	        HAL_Delay(1500);
	  	  	        Frear();
	  	  	        HAL_Delay(500);
	  	  	        angulo = 300;
	  	  	        moverServo(angulo);
	  	  	        HAL_Delay(500);
	  	  	        angulo = 1800;
	  	  	    	moverServo(angulo);
	  	  	    	HAL_Delay(500);
	  	  	    	angulo = 300;
	  	  	    	moverServo(angulo);
	  	  	    	HAL_Delay(500);
	  	  	    	angulo = 1800;
	  	  	    	moverServo(angulo);
	  	  	    	HAL_Delay(500);
	  	  	       while (1)
	  	  	       {
	  	  	         Frear();
	  	  	       }
	  	  	       break;
	  	  	   }
	  HAL_Delay(60);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 72-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 2000-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 72-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 100-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 72-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 100-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 72-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 0xFFFF;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC1;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 10;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */
  //HAL_NVIC_SetPriority(TIM4_IRQn, 0, 0);
  //HAL_NVIC_EnableIRQ(TIM4_IRQn);
  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_ST_GPIO_Port, LED_ST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, EN_MOTOR_E_Pin|EN_MOTOR_D_Pin|DIR_MOTOR_D_Pin|LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_ST_Pin */
  GPIO_InitStruct.Pin = LED_ST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_ST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DIR_MOTOR_E_Pin */
  GPIO_InitStruct.Pin = DIR_MOTOR_E_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DIR_MOTOR_E_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : EN_MOTOR_E_Pin EN_MOTOR_D_Pin DIR_MOTOR_D_Pin LED_Pin */
  GPIO_InitStruct.Pin = EN_MOTOR_E_Pin|EN_MOTOR_D_Pin|DIR_MOTOR_D_Pin|LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : FAULT_MD_Pin FAULT_ME_Pin BOTAO_START_Pin MCD_Pin */
  GPIO_InitStruct.Pin = FAULT_MD_Pin|FAULT_ME_Pin|BOTAO_START_Pin|MCD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : MCE_Pin PB5 */
  GPIO_InitStruct.Pin = MCE_Pin|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void moverServo(angulo) {
    if (angulo < 300) angulo = 300;
    if (angulo > 1800) angulo = 1800;
    TIM1->CCR2 = angulo;
}

// Mover para trás
void mover_Tras() {
	// Motor direito
	HAL_GPIO_WritePin(DIR_MOTOR_D_GPIO_Port, DIR_MOTOR_D_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(EN_MOTOR_D_GPIO_Port, EN_MOTOR_D_Pin, GPIO_PIN_RESET);
	TIM2->CCR4 = velocidadeBase;

	// Motor esquerdo
	HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(EN_MOTOR_E_GPIO_Port, EN_MOTOR_E_Pin, GPIO_PIN_RESET);
	TIM3->CCR1 = velocidadeBase;
}


// Mover para Frente
void mover_Frente() {
  // Motor direito
  HAL_GPIO_WritePin(DIR_MOTOR_D_GPIO_Port, DIR_MOTOR_D_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(EN_MOTOR_D_GPIO_Port, EN_MOTOR_D_Pin, GPIO_PIN_RESET);
  TIM2->CCR4 = velocidadeBase;

  // Motor esquerdo
  HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(EN_MOTOR_E_GPIO_Port, EN_MOTOR_E_Pin, GPIO_PIN_RESET);
  TIM3->CCR1 = velocidadeBase;
}

void curva_Esquerda() {
  // Motor direito
  HAL_GPIO_WritePin(DIR_MOTOR_D_GPIO_Port, DIR_MOTOR_D_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(EN_MOTOR_D_GPIO_Port, EN_MOTOR_D_Pin, GPIO_PIN_RESET);
  TIM2->CCR4 = velocidadeBase;

  // Motor esquerdo
  HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(EN_MOTOR_E_GPIO_Port, EN_MOTOR_E_Pin, GPIO_PIN_RESET);
  TIM3->CCR1 = velocidadeBase;
}

void curva_Direita() {
  // Motor direito
  HAL_GPIO_WritePin(DIR_MOTOR_D_GPIO_Port, DIR_MOTOR_D_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(EN_MOTOR_D_GPIO_Port, EN_MOTOR_D_Pin, GPIO_PIN_RESET);
  TIM2->CCR4 = velocidadeBase;

  // Motor esquerdo
  HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(EN_MOTOR_E_GPIO_Port, EN_MOTOR_E_Pin, GPIO_PIN_RESET);
  TIM3->CCR1 = velocidadeBase;
}

// Parar movimentos
void Frear() {
  // Motor direito
  HAL_GPIO_WritePin(DIR_MOTOR_D_GPIO_Port, DIR_MOTOR_D_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(EN_MOTOR_D_GPIO_Port, EN_MOTOR_D_Pin, GPIO_PIN_RESET);
  TIM2->CCR4 = 0;

  // Motor esquerdo
  HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(EN_MOTOR_E_GPIO_Port, EN_MOTOR_E_Pin, GPIO_PIN_RESET);
  TIM3->CCR1 = 0;
}

void moverMotores(int vEsq, int vDir) {
  // Motor direito
  HAL_GPIO_WritePin(DIR_MOTOR_D_GPIO_Port, DIR_MOTOR_D_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(EN_MOTOR_D_GPIO_Port, EN_MOTOR_D_Pin, GPIO_PIN_RESET);
  TIM2->CCR4 = vDir;

  // Motor esquerdo
  HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(EN_MOTOR_E_GPIO_Port, EN_MOTOR_E_Pin, GPIO_PIN_RESET);
  TIM3->CCR1 = vEsq;
}

void Retornar() {
  Frear();
  HAL_Delay(500);
  Girar_Direita();
  ler_sensores();
  while (leituraSensorS4 < valor_AD_VP) {
    Girar_Direita();
    ler_sensores();
  }
  Girar_Direita();
  ler_sensores();
  while (leituraSensorS1 < valor_AD_VP) {
    Girar_Direita();
    ler_sensores();
  }
}

void Girar_Esquerda(){
  // Motor direito
  HAL_GPIO_WritePin(DIR_MOTOR_D_GPIO_Port, DIR_MOTOR_D_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(EN_MOTOR_D_GPIO_Port, EN_MOTOR_D_Pin, GPIO_PIN_RESET);
  TIM2->CCR4 = velocidadeBase;

  // Motor esquerdo
  HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(EN_MOTOR_E_GPIO_Port, EN_MOTOR_E_Pin, GPIO_PIN_RESET);
  TIM3->CCR1 = velocidadeBase;
}

void Girar_Direita() {
  // Motor direito
  HAL_GPIO_WritePin(DIR_MOTOR_D_GPIO_Port, DIR_MOTOR_D_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(EN_MOTOR_D_GPIO_Port, EN_MOTOR_D_Pin, GPIO_PIN_RESET);
  TIM2->CCR4 = velocidadeBase;

  // Motor esquerdo
  HAL_GPIO_WritePin(DIR_MOTOR_E_GPIO_Port, DIR_MOTOR_E_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(EN_MOTOR_E_GPIO_Port, EN_MOTOR_E_Pin, GPIO_PIN_RESET);
  TIM3->CCR1 = velocidadeBase;
}

void seguirLinhaPID()
{
  ler_sensores();

  int S1 = (leituraSensorS1 < valor_AD_VP) ? 0 : 1;
  int S2 = (leituraSensorS2 < valor_AD_VP) ? 0 : 1;
  int S3 = (leituraSensorS3 < valor_AD_VP) ? 0 : 1;
  int S4 = (leituraSensorS4 < valor_AD_VP) ? 0 : 1;
  int S5 = (leituraSensorS5 < valor_AD_VP) ? 0 : 1;

  int somaPesos = (S1 * 0) + (S2 * 1) + (S3 * -1) + (S4 * 2) + (S5 * -2);
  int numAtivos = S1 + S2 + S3 + S4 + S5;

  if (numAtivos > 0)
    erro = (float)somaPesos / numAtivos;

  tempoAtual = HAL_GetTick(); // retorna ms

  if (tempoAnterior == 0) {
      tempoAnterior = tempoAtual;  // inicializa na primeira chamada
  }

  deltaT = (tempoAtual - tempoAnterior) / 1000.0f;

  if (deltaT <= 0.0f) {
      deltaT = 0.001f; // evita divisão por zero (1 ms mínimo)
  }

  tempoAnterior = tempoAtual;

  //PID
  integral += erro * deltaT;
  float derivada = (erro - erroAnterior) / deltaT;
  erroAnterior = erro;

  float correcao = (Kp * erro) + (Ki * integral) + (Kd * derivada);

  velEsq = velocidadeBase - correcao;
  velDir = velocidadeBase + correcao;

  if (velEsq < 0) velEsq = 0;
  if (velEsq > velocidadeBase) velEsq = velocidadeBase;
  if (velDir < 0) velDir = 0;
  if (velDir > velocidadeBase) velDir = velocidadeBase;

  moverMotores(velEsq, velDir);
}

static void ler_ADCs(uint32_t channel){
	ADC_ChannelConfTypeDef sConfig = {0};
	sConfig.Channel = channel;
	sConfig.Rank = ADC_REGULAR_RANK_1;
	sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
	  Error_Handler();
	}
}

void ler_sensores() {
	ler_ADCs(ADC_CHANNEL_0);
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1, 100);
	leituraSensorS5 = (HAL_ADC_GetValue(&hadc1));

	ler_ADCs(ADC_CHANNEL_1);
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1, 100);
	leituraSensorS3 = (HAL_ADC_GetValue(&hadc1));

	ler_ADCs(ADC_CHANNEL_2);
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1, 100);
	leituraSensorS1 = (HAL_ADC_GetValue(&hadc1));

	ler_ADCs(ADC_CHANNEL_3);
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1, 100);
	leituraSensorS2 = (HAL_ADC_GetValue(&hadc1));

	ler_ADCs(ADC_CHANNEL_4);
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1, 100);
	leituraSensorS4 = (HAL_ADC_GetValue(&hadc1));
}

void Obstaculo() {
  curva_Direita();
  HAL_Delay(Delay_1);
  Frear();
  HAL_Delay(500);
  mover_Frente();
  HAL_Delay(Delay_3);
  Frear();
  HAL_Delay(500);
  curva_Esquerda();
  HAL_Delay(Delay_5);
  Frear();
  HAL_Delay(500);
  mover_Frente();
  HAL_Delay(Delay_7);
  Frear();
  HAL_Delay(500);
  curva_Esquerda();
  HAL_Delay(Delay_9);
  Frear();
  HAL_Delay(500);
  mover_Frente();
  ler_sensores();
  while (leituraSensorS1 < valor_AD_VP) {
    mover_Frente();
    ler_sensores();
  }
  while (leituraSensorS3 < valor_AD_VP) {
    Girar_Direita();
    ler_sensores();
  }
  Obs = 1;
}

void Falha_linha() {
  mover_Frente();
  if (memoria == 0) {
    tempoSemLinha = HAL_GetTick();
    memoria = 1;
    mover_Frente();
  } else if (memoria == 1) {
    if ((HAL_GetTick() - tempoSemLinha) < 1000) {
      mover_Frente();
    } else {
      Frear();
      HAL_Delay(300);
      mover_Tras();
      ler_sensores();
      while (leituraSensorS1 < valor_AD_VP) {
        mover_Tras();
        ler_sensores();
      }
    }
  }
  ler_sensores();
  if (leituraSensorS1 > valor_AD_VP || leituraSensorS2 > valor_AD_VP || leituraSensorS3 > valor_AD_VP || leituraSensorS4 > valor_AD_VP || leituraSensorS5 > valor_AD_VP) {
    memoria = 0;
  }
}

void RESGATAR_OBJETO() {
	if (Resgatando == 0){
		ler_ADCs(ADC_CHANNEL_5);
		HAL_ADC_Start(&hadc1);
		HAL_ADC_PollForConversion(&hadc1, 100);
		leituraSensorGarra = (HAL_ADC_GetValue(&hadc1));
		if (leituraSensorGarra > 1000) {
		Frear();
		HAL_Delay(200);
		angulo = 300;
		moverServo(angulo);
		Resgatando = 1;
		Retornar();
		integral = 0;
		erroAnterior = 0;
		}
	}
}


void Sensor_ultrassonico(void)
{
	HCSR04_Trigger();
	HAL_Delay(60);
}

void HCSR04_Trigger(void)
{
    //Reinicia contadores e flags
	__HAL_TIM_SET_COUNTER(&htim4, 0); //Zera o contador
	HAL_TIM_OC_Start(&htim4, TIM_CHANNEL_1); //Gera pulso no OC
	HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_2); //Habilita captura com interrupção
	HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_3); //Habilita captura com interrupção
	__HAL_TIM_SET_COUNTER(&htim4, 0); //Zera o contador
}


void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {
        if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) // Rising PB7
        {
            IC_Rising = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);

        }
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) // Falling PB8
        {
            IC_Falling = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);

            uint32_t diff;
            if (IC_Falling > IC_Rising)
                diff = IC_Falling - IC_Rising;
            else
                diff = (0xFFFF - IC_Rising) + IC_Falling;

            time_us = (float)diff;
            distancia = (time_us * 0.0343f) / 2.0f;

            // Para captura até o próximo trigger
            HAL_TIM_IC_Stop_IT(&htim4, TIM_CHANNEL_2);
            HAL_TIM_IC_Stop_IT(&htim4, TIM_CHANNEL_3);
        }
    }
}


/* USER CODE END 4 */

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
