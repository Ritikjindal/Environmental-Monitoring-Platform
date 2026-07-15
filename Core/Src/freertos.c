/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LPTIM1_TICKS_PER_SEC   256U   /* LSE 32.768kHz / 128 = 256 Hz exactly */
#define LPTIM1_MAX_TICKS       0xFFFFU   /* 16-bit counter */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern I2C_HandleTypeDef   hi2c1;
extern UART_HandleTypeDef  huart2;
extern LPTIM_HandleTypeDef hlptim1;
/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static bool LowPower_PeripheralsBusy(void);
/* USER CODE END FunctionPrototypes */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */


/**
  * @brief  True if an I2C1 or USART2 DMA transfer is currently in flight.
  *         We must never enter STOP2 mid-transfer.
  */
static bool LowPower_PeripheralsBusy(void)
{
    if (hi2c1.State != HAL_I2C_STATE_READY)
    {
        return true;
    }
    if (huart2.gState != HAL_UART_STATE_READY)
    {
        return true;
    }
    return false;
}

/**
  * @brief  Overrides FreeRTOS's default tickless-idle sleep.
  *
  * The default implementation drives sleep timing off SysTick, which can't
  * run in STOP2 (its clock is the core clock, which stops). This replaces
  * it entirely: arm LPTIM1 (clocked from LSI, survives STOP2) for the
  * requested idle duration, enter STOP2, and on wake restore the system
  * clock and tell FreeRTOS how many ticks actually elapsed.
  */
void vPortSuppressTicksAndSleep(TickType_t xExpectedIdleTime)
{
    uint32_t lptimTicks;
    uint32_t elapsedLptimTicks;
    TickType_t elapsedOSTicks;

    __disable_irq();
    __asm volatile ("dsb");
    __asm volatile ("isb");

    if (eTaskConfirmSleepModeStatus() == eAbortSleep)
    {
        __enable_irq();
        return;
    }

    if (LowPower_PeripheralsBusy())
    {
        __enable_irq();
        return;
    }

    lptimTicks = (uint32_t)(((uint64_t)xExpectedIdleTime * LPTIM1_TICKS_PER_SEC) / configTICK_RATE_HZ);
    if (lptimTicks == 0U)        { lptimTicks = 1U; }
    if (lptimTicks > LPTIM1_MAX_TICKS) { lptimTicks = LPTIM1_MAX_TICKS; }

    HAL_SuspendTick();
    SysTick->CTRL &= ~SysTick_CTRL_TICKINT_Msk;

    if (HAL_LPTIM_TimeOut_Start_IT(&hlptim1, LPTIM1_MAX_TICKS, (uint16_t)lptimTicks) == HAL_OK)
    {
        //HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);

        HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI);

        //HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

        /* Read the real elapsed count BEFORE stopping the timer - this is
           the actual elapsed time regardless of what caused the wake. If
           something other than the compare-match woke us early, this will
           read back less than lptimTicks, and we must not claim more idle
           time passed than genuinely did. */
        elapsedLptimTicks = HAL_LPTIM_ReadCounter(&hlptim1);
        if (elapsedLptimTicks > lptimTicks)
        {
            elapsedLptimTicks = lptimTicks;   /* compare match already reached, clamp */
        }

        HAL_LPTIM_TimeOut_Stop_IT(&hlptim1);
        SystemClock_Config();

        elapsedOSTicks = (TickType_t)(((uint64_t)elapsedLptimTicks * configTICK_RATE_HZ) / LPTIM1_TICKS_PER_SEC);
        if (elapsedOSTicks > xExpectedIdleTime)
        {
            elapsedOSTicks = xExpectedIdleTime;
        }

        vTaskStepTick(elapsedOSTicks);
    }

    SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;
    HAL_ResumeTick();

    __enable_irq();
}


/* USER CODE END Application */

