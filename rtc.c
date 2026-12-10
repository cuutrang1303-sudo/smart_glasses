
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    rtc.c
  * @brief   RTC configuration - STM32F103C8T6
  *          Set date/time only once using Backup Register DR1
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "rtc.h"
#include "main.h"

/* USER CODE BEGIN 0 */

/* Doi marker de buoc cai dat lai RTC lan nay */
#define RTC_INITIALIZED_MARKER  0x2027U

/* USER CODE END 0 */

RTC_HandleTypeDef hrtc;

/* RTC init function */
void MX_RTC_Init(void)
{
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};

    /* RTC configuration */
    hrtc.Instance = RTC;
    hrtc.Init.AsynchPrediv = RTC_AUTO_1_SECOND;
    hrtc.Init.OutPut = RTC_OUTPUTSOURCE_ALARM;

    if (HAL_RTC_Init(&hrtc) != HAL_OK)
    {
        Error_Handler();
    }

    /* USER CODE BEGIN Check_RTC_BKUP */

    /*
       Kiem tra Backup Register DR1.

       Neu chua co marker 0x2026:
       -> Cai dat ngay gio moi.

       Neu da co marker:
       -> Giu nguyen ngay gio RTC dang chay.
    */

    if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1)
        != RTC_INITIALIZED_MARKER)
    {

        /* =================================
           CAI DAT GIO: 09:13:00
           ================================= */

       sTime.Hours = 11;
sTime.Minutes = 13;
sTime.Seconds = 0;

if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK)
{
    Error_Handler();
}

        /* =================================
           CAI DAT NGAY: 13/03/2026
           ================================= */

        sDate.Date = 12;
        sDate.Month = RTC_MONTH_DECEMBER;
        sDate.Year = 26;
        sDate.WeekDay = RTC_WEEKDAY_SATURDAY;

        if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN)
            != HAL_OK)
        {
            Error_Handler();
        }

        /* =================================
           LUU MARKER VAO BACKUP REGISTER
           ================================= */

        HAL_RTCEx_BKUPWrite(
            &hrtc,
            RTC_BKP_DR1,
            RTC_INITIALIZED_MARKER
        );
    }

    /* USER CODE END Check_RTC_BKUP */
}


/**
  * @brief RTC MSP Initialization
  */
void HAL_RTC_MspInit(RTC_HandleTypeDef* rtcHandle)
{
    if (rtcHandle->Instance == RTC)
    {
        /* USER CODE BEGIN RTC_MspInit 0 */
        /* USER CODE END RTC_MspInit 0 */

        /* Enable backup domain access */
        HAL_PWR_EnableBkUpAccess();

        /* Enable BKP clock */
        __HAL_RCC_BKP_CLK_ENABLE();

        /* Enable RTC clock */
        __HAL_RCC_RTC_ENABLE();

        /* USER CODE BEGIN RTC_MspInit 1 */
        /* USER CODE END RTC_MspInit 1 */
    }
}


/**
  * @brief RTC MSP De-Initialization
  */
void HAL_RTC_MspDeInit(RTC_HandleTypeDef* rtcHandle)
{
    if (rtcHandle->Instance == RTC)
    {
        /* USER CODE BEGIN RTC_MspDeInit 0 */
        /* USER CODE END RTC_MspDeInit 0 */

        /* Disable RTC clock */
        __HAL_RCC_RTC_DISABLE();

        /* USER CODE BEGIN RTC_MspDeInit 1 */
        /* USER CODE END RTC_MspDeInit 1 */
    }
}

/* USER CODE BEGIN 1 */
/* USER CODE END 1 */
