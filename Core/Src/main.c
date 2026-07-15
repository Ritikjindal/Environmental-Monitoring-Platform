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
#include "cmsis_os.h"
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "string.h"
#include "stdio.h"
#include "sensor_manager.h"
#include "circular_buffer.h"
#include "diskio.h"
#include "sd_spi.h"
#include "stdbool.h"
uint8_t chip_id;
uint8_t reg = 0xD0;
uint8_t status;
extern osSemaphoreId_t bh1750_tx_sem;
extern osSemaphoreId_t bh1750_rx_sem;
extern osSemaphoreId_t bme680_tx_sem;
extern osSemaphoreId_t bme680_rx_sem;
extern RTC_HandleTypeDef hrtc;
CircularBuffer_t sensorHistory;
#define SENSOR_INTERVAL_MIN_MS      2000U
#define SENSOR_INTERVAL_MAX_MS      15000U
#define SENSOR_INTERVAL_STEP_MS     2000U
#define MIN_SAMPLES_FOR_AVERAGE     5U

#define STABLE_TEMP_THRESHOLD       0.55f
#define STABLE_HUMIDITY_THRESHOLD   3.0f
#define STABLE_PRESSURE_THRESHOLD   100.0f
#define STABLE_GAS_THRESHOLD_PCT    0.12f
#define STABLE_LUX_THRESHOLD_PCT    0.1f
#define GAS_BURNIN_PERIOD_MS   1800000U  /* 30 min */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RTC_BKUP_MAGIC   0x32F2U
#define RTC_BKP_SEED_MAGIC   RTC_BKP_DR0
#define RTC_BKP_BURNIN_REF   RTC_BKP_DR1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_tx;
DMA_HandleTypeDef hdma_i2c1_rx;

LPTIM_HandleTypeDef hlptim1;

RTC_HandleTypeDef hrtc;

SPI_HandleTypeDef hspi2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart2_tx;

/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for UARTTask */
osThreadId_t UARTTaskHandle;
const osThreadAttr_t UARTTask_attributes = {
  .name = "UARTTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LogTask */
osThreadId_t LogTaskHandle;
const osThreadAttr_t LogTask_attributes = {
  .name = "LogTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for SensorQueue */
osMessageQueueId_t SensorQueueHandle;
const osMessageQueueAttr_t SensorQueue_attributes = {
  .name = "SensorQueue"
};
/* Definitions for LogQueue */
osMessageQueueId_t LogQueueHandle;
const osMessageQueueAttr_t LogQueue_attributes = {
  .name = "LogQueue"
};
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_LPTIM1_Init(void);
static void MX_SPI2_Init(void);
static void MX_RTC_Init(void);
static void MX_USART1_UART_Init(void);
void StartSensorTask(void *argument);
void StartUARTTask(void *argument);
void StartLogTask(void *argument);

/* USER CODE BEGIN PFP */
volatile I2C1_PendingOp_t i2c1_pending_op = I2C1_OP_NONE;
volatile bool i2c1_last_op_failed = false;
static void RTC_SeedFromBuildTimeIfNeeded(void);

void I2C1_SetPendingOp(I2C1_PendingOp_t op)
{
    i2c1_pending_op = op;
    i2c1_last_op_failed = false;
}

bool I2C1_CheckAndClearError(void)
{
    bool failed = i2c1_last_op_failed;
    i2c1_last_op_failed = false;
    return failed;
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c){
    if(hi2c->Instance == I2C1){
        i2c1_pending_op = I2C1_OP_NONE;
        osSemaphoreRelease(bh1750_tx_sem);
    }
}
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c){
    if(hi2c->Instance == I2C1){
        i2c1_pending_op = I2C1_OP_NONE;
        osSemaphoreRelease(bh1750_rx_sem);
    }
}
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c){
    if(hi2c->Instance == I2C1){
        i2c1_pending_op = I2C1_OP_NONE;
        osSemaphoreRelease(bme680_tx_sem);
    }
}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c){
    if(hi2c->Instance == I2C1){
        i2c1_pending_op = I2C1_OP_NONE;
        osSemaphoreRelease(bme680_rx_sem);
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance != I2C1)
    {
        return;
    }
    i2c1_last_op_failed = true;
    switch (i2c1_pending_op)
    {
        case I2C1_OP_BME680_TX: osSemaphoreRelease(bme680_tx_sem); break;
        case I2C1_OP_BME680_RX: osSemaphoreRelease(bme680_rx_sem); break;
        case I2C1_OP_BH1750_TX: osSemaphoreRelease(bh1750_tx_sem); break;
        case I2C1_OP_BH1750_RX: osSemaphoreRelease(bh1750_rx_sem); break;
        default: break;
    }

    i2c1_pending_op = I2C1_OP_NONE;
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static inline float abs_f(float v) { return (v < 0.0f) ? -v : v; };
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
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_LPTIM1_Init();
  MX_SPI2_Init();
  MX_FATFS_Init();
  MX_RTC_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  //HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, 0x0000);
  //HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x0000);
  RTC_SeedFromBuildTimeIfNeeded();
  CB_Init(&sensorHistory);

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  SensorQueueHandle = osMessageQueueNew (10, sizeof(SensorData_t), &SensorQueue_attributes);
  LogQueueHandle = osMessageQueueNew (10, sizeof(SensorData_t), &LogQueue_attributes);
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);

  /* creation of UARTTask */
  UARTTaskHandle = osThreadNew(StartUARTTask, NULL, &UARTTask_attributes);

  /* creation of LogTask */
  LogTaskHandle = osThreadNew(StartLogTask, NULL, &LogTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00100D14;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief LPTIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPTIM1_Init(void)
{

  /* USER CODE BEGIN LPTIM1_Init 0 */

  /* USER CODE END LPTIM1_Init 0 */

  /* USER CODE BEGIN LPTIM1_Init 1 */

  /* USER CODE END LPTIM1_Init 1 */
  hlptim1.Instance = LPTIM1;
  hlptim1.Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
  hlptim1.Init.Clock.Prescaler = LPTIM_PRESCALER_DIV128;
  hlptim1.Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
  hlptim1.Init.OutputPolarity = LPTIM_OUTPUTPOLARITY_HIGH;
  hlptim1.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
  hlptim1.Init.CounterSource = LPTIM_COUNTERSOURCE_INTERNAL;
  hlptim1.Init.Input1Source = LPTIM_INPUT1SOURCE_GPIO;
  hlptim1.Init.Input2Source = LPTIM_INPUT2SOURCE_GPIO;
  if (HAL_LPTIM_Init(&hlptim1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPTIM1_Init 2 */

  /* USER CODE END LPTIM1_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */
  if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR0) == RTC_BKUP_MAGIC)
  {
      return;   /* calendar already running since the last genuine power-up - leave it alone */
  }
  /* USER CODE END Check_RTC_BKUP */

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x0;
  sTime.Minutes = 0x0;
  sTime.Seconds = 0x0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 0x1;
  sDate.Year = 0x0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */
  RTC_SeedFromBuildTimeIfNeeded();

  HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, RTC_BKUP_MAGIC);
  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}
int __io_putchar(int ch)

{

    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);

    return ch;

}
/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  /* DMA1_Channel7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);
  /* DMA2_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Channel6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Channel6_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static volatile bool lptim1_wake_flag = false;

void HAL_LPTIM_CompareMatchCallback(LPTIM_HandleTypeDef *hlptim)
{
    if (hlptim->Instance == LPTIM1)
    {
        lptim1_wake_flag = true;
    }
}

void LowPower_TestStop2(uint32_t seconds)
{
    /* Prescaler=128 on LSI (~32kHz) -> ~250 ticks/sec. Re-derive this if
       you picked a different prescaler in CubeMX. */
    uint32_t targetTicks = seconds * 250U;
    if (targetTicks > 0xFFFFU) targetTicks = 0xFFFFU;   /* 16-bit counter cap */

    lptim1_wake_flag = false;

    printf("Entering STOP2 for ~%lu s...\r\n", seconds);
    HAL_Delay(50);   /* let the UART message actually finish transmitting first */

    HAL_SuspendTick();   /* TIM4 can't run in STOP2 either - stop it cleanly */

    if (HAL_LPTIM_TimeOut_Start_IT(&hlptim1, 0xFFFF, (uint16_t)targetTicks) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI);

    /* --- execution resumes here after wake --- */

    SystemClock_Config();          /* STOP2 always wakes on MSI - restore our real clock */
    HAL_ResumeTick();
    HAL_LPTIM_TimeOut_Stop_IT(&hlptim1);

    printf("Woke up! wake_flag=%d\r\n", lptim1_wake_flag);
}


static void RTC_SeedFromBuildTimeIfNeeded(void)
{
    if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_SEED_MAGIC) == RTC_BKUP_MAGIC)
    {
        return;   /* already running since last genuine power-up, leave it alone */
    }

    static const char monthNames[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    char monStr[4];
    int day, year, hour, min, sec;
    sscanf(__DATE__, "%3s %d %d", monStr, &day, &year);
    sscanf(__TIME__, "%d:%d:%d", &hour, &min, &sec);
    int month = (strstr(monthNames, monStr) - monthNames) / 3 + 1;

    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};
    sTime.Hours   = hour;
    sTime.Minutes = min;
    sTime.Seconds = sec;
    sDate.Date    = day;
    sDate.Month   = month;
    sDate.Year    = year - 2000;

    HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
    HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

    uint32_t burninRef = ((uint32_t)hour << 16) | ((uint32_t)min << 8) | (uint32_t)sec;
    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_BURNIN_REF, burninRef);

    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_SEED_MAGIC, RTC_BKUP_MAGIC);
}

/**
  * @brief  Seconds elapsed since the board's last genuine power-up.
  * @note   Same-day arithmetic only - doesn't handle a burn-in window
  *         spanning midnight. Fine for a ~15-20 min window; not worth
  *         the extra date-rollover code for a benchtop dev session.
  */
static uint32_t GasBurninElapsedSeconds(void)
{
    uint32_t ref = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_BURNIN_REF);
    uint8_t refHour = (ref >> 16) & 0xFF;
    uint8_t refMin  = (ref >> 8)  & 0xFF;
    uint8_t refSec  = ref & 0xFF;
    uint32_t refSeconds = (uint32_t)refHour * 3600U + (uint32_t)refMin * 60U + refSec;

    RTC_TimeTypeDef sTime;
    RTC_DateTypeDef sDate;
    HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);   /* required to unlock shadow regs */
    uint32_t nowSeconds = (uint32_t)sTime.Hours * 3600U + (uint32_t)sTime.Minutes * 60U + sTime.Seconds;

    if (nowSeconds < refSeconds)
    {
        return 0xFFFFFFFFU;   /* crossed midnight - treat as "burn-in long done" rather than wrap negative */
    }
    return nowSeconds - refSeconds;
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartSensorTask */
/**
  * @brief  Function implementing the SensorTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  SensorManager_Init(&hi2c1);
  SensorData_t sensordata;
  uint32_t sampleIntervalMs = SENSOR_INTERVAL_MIN_MS;
  TickType_t xLastWakeTime = xTaskGetTickCount();

  while(1)
  {
     if(SensorManager_Update(&sensordata) == HAL_OK){

    	 RTC_TimeTypeDef sTime;
    	 RTC_DateTypeDef sDate;

    	 HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
    	 HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

    	 sensordata.rtc_hour   = sTime.Hours;
    	 sensordata.rtc_minute = sTime.Minutes;
    	 sensordata.rtc_second = sTime.Seconds;
    	 sensordata.rtc_day    = sDate.Date;
    	 sensordata.rtc_month  = sDate.Month;
    	 sensordata.rtc_year   = sDate.Year + 2000U;
    	 SensorData_t avg;

    	 bool haveAvg = (sensorHistory.count >= MIN_SAMPLES_FOR_AVERAGE) &&
    	                CB_GetAverage(&sensorHistory, &avg);

    	 CB_Push(&sensorHistory, &sensordata);

    	 osMessageQueuePut(SensorQueueHandle, &sensordata, 0, 0);
    	 osMessageQueuePut(LogQueueHandle, &sensordata, 0, 0);

        if (haveAvg)
        {
            float luxThresh = (avg.lux > 1.0f) ? (avg.lux * STABLE_LUX_THRESHOLD_PCT) : 1.0f;
            float gasThresh = avg.gas_resistance * STABLE_GAS_THRESHOLD_PCT;

            bool burninDone = GasBurninElapsedSeconds() >= (GAS_BURNIN_PERIOD_MS / 1000U);
            bool gasComparable = burninDone && sensordata.gas_valid && avg.gas_valid;

            bool stable =
                (abs_f(sensordata.temperature - avg.temperature) < STABLE_TEMP_THRESHOLD)     &&
                (abs_f(sensordata.humidity     - avg.humidity)     < STABLE_HUMIDITY_THRESHOLD) &&
                (abs_f(sensordata.pressure     - avg.pressure)     < STABLE_PRESSURE_THRESHOLD) &&
                (abs_f(sensordata.lux          - avg.lux)          < luxThresh)                 &&
                (!gasComparable ||
                 (abs_f(sensordata.gas_resistance - avg.gas_resistance) < gasThresh));

            if (stable)
            {
                sampleIntervalMs += SENSOR_INTERVAL_STEP_MS;
                if (sampleIntervalMs > SENSOR_INTERVAL_MAX_MS)
                    sampleIntervalMs = SENSOR_INTERVAL_MAX_MS;
            }
            else
            {
                sampleIntervalMs = SENSOR_INTERVAL_MIN_MS;
            }
        }
     }
     else{
        sampleIntervalMs = SENSOR_INTERVAL_MIN_MS;
     }

     vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(sampleIntervalMs));
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartUARTTask */
/**
* @brief Function implementing the UARTTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUARTTask */
void StartUARTTask(void *argument)
{
  /* USER CODE BEGIN StartUARTTask */
    SensorData_t sensordata;
    static char txBuffer[200];
    static char bleBuffer[200];
    while (1)
    {

        if (osMessageQueueGet(SensorQueueHandle, &sensordata, NULL, osWaitForever) == osOK)
        {
            int len;
            len = snprintf(txBuffer, sizeof(txBuffer),
                    "%02d:%02d:%02d "
                    "T=%.2f C H=%.2f %% P=%.2f Pa "
                    "G=%.2f(valid=%d) Ohm L=%.2f\r\n",
                    sensordata.rtc_hour, sensordata.rtc_minute, sensordata.rtc_second,
                    sensordata.temperature,
                    sensordata.humidity,
                    sensordata.pressure,
                    sensordata.gas_resistance,
                    sensordata.gas_valid,
                    sensordata.lux);
            HAL_UART_Transmit_DMA(&huart2, (uint8_t *)txBuffer, len);


            snprintf(bleBuffer,
                     sizeof(bleBuffer),
                     "%04u-%02u-%02u,%02u:%02u:%02u,%.2f,%.2f,%.2f,%.2f,%d,%.2f\r\n",
                     sensordata.rtc_year,
                     sensordata.rtc_month,
                     sensordata.rtc_day,
                     sensordata.rtc_hour,
                     sensordata.rtc_minute,
                     sensordata.rtc_second,
                     sensordata.temperature,
                     sensordata.humidity,
                     sensordata.pressure,
                     sensordata.gas_resistance,
                     sensordata.gas_valid,
                     sensordata.lux);

            HAL_UART_Transmit(&huart1,
                              (uint8_t *)bleBuffer,
                              strlen(bleBuffer),
                              HAL_MAX_DELAY);
        }
    }
  /* USER CODE END StartUARTTask */
}

/* USER CODE BEGIN Header_StartLogTask */
/**
* @brief Function implementing the LogTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLogTask */
void StartLogTask(void *argument)
{
  /* USER CODE BEGIN StartLogTask */
  SensorData_t sensordata;
  static char rowBuf[200];
  FATFS fs;
  FIL file;
  FRESULT fres;
  UINT bw;
  uint32_t rowsSinceSync = 0;
  bool fileOpen = false;

  /* Step 1: mount the filesystem */
  fres = f_mount(&fs, "", 1);
  if (fres != FR_OK)
  {
      printf("LogTask: f_mount failed (%d)\r\n", fres);
      vTaskDelete(NULL);   /* nothing we can do without a filesystem */
      return;
  }

  /* Step 2: open/create the log file in append mode so each power cycle
     adds to the existing file rather than overwriting it. FA_OPEN_APPEND
     creates the file if it doesn't exist yet, appends if it does. */
  fres = f_open(&file, "envlog.csv", FA_OPEN_APPEND | FA_WRITE);
  if (fres != FR_OK)
  {
      printf("LogTask: f_open failed (%d)\r\n", fres);
      f_mount(NULL, "", 0);
      vTaskDelete(NULL);
      return;
  }
  fileOpen = true;

  /* Step 3: write a header row only if this is a brand-new file (size==0).
     On subsequent power cycles the file already has data so we skip it. */
  if (f_size(&file) == 0)
  {
	  f_write(&file,
	      "date,time,temp_C,humidity_pct,"
	      "pressure_Pa,gas_resistance_Ohm,"
	      "gas_valid,lux\r\n", 120, &bw);
      f_sync(&file);
  }

  /* Step 4: consume readings from LogQueueHandle and write CSV rows */
  while (1)
  {
      if (osMessageQueueGet(LogQueueHandle, &sensordata, NULL, osWaitForever) == osOK)
      {
    	  int len = snprintf(rowBuf, sizeof(rowBuf),
    	      "%04u-%02u-%02u,%02u:%02u:%02u,"
    	      "%.2f,"
    	      "%.2f,"
    	      "%.2f,"
    	      "%.2f,%d,"
    	      "%.2f\r\n",
    	      sensordata.rtc_year, sensordata.rtc_month, sensordata.rtc_day,
    	      sensordata.rtc_hour, sensordata.rtc_minute, sensordata.rtc_second,
    	      sensordata.temperature,
    	      sensordata.humidity,
    	      sensordata.pressure,
    	      sensordata.gas_resistance,
    	      sensordata.gas_valid,
    	      sensordata.lux);

          if (len > 0 && len < (int)sizeof(rowBuf))
          {
              fres = f_write(&file, rowBuf, (UINT)len, &bw);
              if (fres != FR_OK || bw != (UINT)len)
              {
                  printf("LogTask: write error (%d)\r\n", fres);
              }
              else
              {
                  rowsSinceSync++;
                  if (rowsSinceSync >= 10U)
                  {
                      f_sync(&file);
                      rowsSinceSync = 0;
                  }
              }
          }
      }
  }
  /* USER CODE END StartLogTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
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
