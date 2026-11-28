/* USER CODE BEGIN Header */

/**

  ******************************************************************************

  * @file           : main.c

  * @brief          : ECU 2 - Actionnement et commande de direction

  *                   ADC1 (PA1 consigne, PB0 retour) en DMA, PWM servo sur PD12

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

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ANGLE_MAX_DEG10       300     /* +/-30,0 degres */
#define ADC_FB_MIN            0U
#define ADC_FB_MAX            4095U
#define ERR_SEUIL_DEG10       50      /* Seuil initial : 5,0 degres, a calibrer */
#define ERR_DUREE_MS          500U
#define CAN_TIMEOUT_MS        100U    /* A valider selon la periode CAN reelle */
#define CAN_ID_ANGLES         0x123U
#define CAN_FRAME_DLC         6U
#define REDUNDANCY_MAX_DEG10  50      /* Seuil initial : 5,0 degres, a calibrer */
#define SERVO_CENTRE_US       1500
#define SERVO_DELTA_US        500     /* +/-30 degres -> +/-500 us */
#define SERVO_MIN_US          1000    /* limites initiales de banc, a calibrer */
#define SERVO_MAX_US          2000
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
volatile uint16_t adc_buf[2];       /* [0] PA1 non utilisee ici, [1] PB0 retour servo */
volatile uint16_t adc_fb = 0U;
volatile int16_t angle_req = 0;     /* consigne recue par CAN, en dixiemes de degre */
volatile int16_t angle_fb = 0;
volatile int16_t angle_err = 0;
volatile uint8_t fault = 1U;
volatile uint16_t servo_us = SERVO_CENTRE_US;
volatile float angle_req_deg = 0.0f;
volatile float angle_fb_deg = 0.0f;
volatile float angle_err_deg = 0.0f;
static uint32_t t_err_start = 0U;

/* Variables partagees entre callback CAN (interruption) et boucle principale. */
volatile int16_t can_angle_rx = 0;
volatile uint8_t can_message_received = 0U;
volatile uint8_t can_rx_valid = 0U;
volatile uint32_t can_last_rx_tick = 0U;
volatile HAL_StatusTypeDef pwm_start_status;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM4_Init(void);
static void MX_CAN1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static int16_t adc_to_angle(uint16_t adc, uint16_t adc_min, uint16_t adc_max)
{
    int32_t span;
    if (adc_max <= adc_min) return 0;
    if (adc < adc_min) adc = adc_min;
    if (adc > adc_max) adc = adc_max;
    span = (int32_t)adc_max - (int32_t)adc_min;
    return (int16_t)(-ANGLE_MAX_DEG10 +
           (((int32_t)adc - (int32_t)adc_min) * 2 * ANGLE_MAX_DEG10) / span);
}

static void servo_set_us(int32_t us)
{
    if (us < SERVO_MIN_US) us = SERVO_MIN_US;
    if (us > SERVO_MAX_US) us = SERVO_MAX_US;
    servo_us = (uint16_t)us;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (uint32_t)us);
}

static void CAN_Filter_Config(void)
{
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0U;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = (uint32_t)(CAN_ID_ANGLES << 5);
    filter.FilterIdLow = 0U;
    filter.FilterMaskIdHigh = (uint32_t)(0x7FFU << 5);
    filter.FilterMaskIdLow = 0U;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14U;
    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) Error_Handler();
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM4_Init();
  MX_CAN1_Init();

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, 2U) != HAL_OK) Error_Handler();

  servo_set_us(SERVO_CENTRE_US);
  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

  CAN_Filter_Config();
  if (HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    Error_Handler();
  }

  /* Boucle de commande periodique : consigne CAN, retour reel sur PB0. */
  while (1)
  {
    uint32_t now = HAL_GetTick();
    uint8_t message_ok = can_rx_valid;
    uint32_t last_rx = can_last_rx_tick;

    if ((message_ok != 0U) && ((uint32_t)(now - last_rx) <= CAN_TIMEOUT_MS))
    {
      int16_t requested_angle = can_angle_rx;
      adc_fb = adc_buf[1];
      angle_req = requested_angle;
      angle_fb = adc_to_angle(adc_fb, ADC_FB_MIN, ADC_FB_MAX);
      angle_err = (int16_t)(angle_req - angle_fb);

      angle_req_deg = (float)angle_req / 10.0f;
      angle_fb_deg  = (float)angle_fb / 10.0f;
      angle_err_deg = (float)angle_err / 10.0f;

      if ((angle_err > ERR_SEUIL_DEG10) || (angle_err < -ERR_SEUIL_DEG10))
      {
        if (t_err_start == 0U) t_err_start = now;
        if ((uint32_t)(now - t_err_start) >= ERR_DUREE_MS) fault = 1U;
      }
      else
      {
        t_err_start = 0U;
        fault = 0U;
      }

      /* Commande derivee de la trame CAN, et non du potentiometre PA1 local. */
      servo_set_us(SERVO_CENTRE_US +
                   (((int32_t)requested_angle * SERVO_DELTA_US) / ANGLE_MAX_DEG10));
    }
    else
    {
      /* Perte/absence de trame : position neutre de banc uniquement. */
      fault = 1U;
      t_err_start = 0U;
      servo_set_us(SERVO_CENTRE_US);
    }

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, (fault != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_Delay(20U);
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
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

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_10TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 83;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 19999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pin : PD14 */
  GPIO_InitStruct.Pin = GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */

/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    int16_t angle_1_rx;
    int16_t angle_2_rx;
    int16_t diff_rx;
    int32_t calculated_diff;

    if ((hcan == NULL) || (hcan->Instance != CAN1)) return;

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) return;

    if ((rx_header.IDE != CAN_ID_STD) || (rx_header.RTR != CAN_RTR_DATA) ||
        (rx_header.StdId != CAN_ID_ANGLES) || (rx_header.DLC != CAN_FRAME_DLC))
    {
        return;
    }

    /* Protocole commun ECU1/ECU2 : trois int16 signes en Big Endian. */
    angle_1_rx = (int16_t)(((uint16_t)rx_data[0] << 8) | (uint16_t)rx_data[1]);
    angle_2_rx = (int16_t)(((uint16_t)rx_data[2] << 8) | (uint16_t)rx_data[3]);
    diff_rx    = (int16_t)(((uint16_t)rx_data[4] << 8) | (uint16_t)rx_data[5]);
    calculated_diff = (int32_t)angle_1_rx - (int32_t)angle_2_rx;

    can_last_rx_tick = HAL_GetTick();
    can_message_received = 1U;
    can_rx_valid = 0U;

    /* Controle de coherence de la trame et accord des deux capteurs redondants. */
    if ((angle_1_rx < -ANGLE_MAX_DEG10) || (angle_1_rx > ANGLE_MAX_DEG10) ||
        (angle_2_rx < -ANGLE_MAX_DEG10) || (angle_2_rx > ANGLE_MAX_DEG10) ||
        (calculated_diff != (int32_t)diff_rx) ||
        (calculated_diff > REDUNDANCY_MAX_DEG10) ||
        (calculated_diff < -REDUNDANCY_MAX_DEG10))
    {
        return;
    }

    can_angle_rx = angle_1_rx;
    can_rx_valid = 1U;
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

#ifdef  USE_FULL_ASSERT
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