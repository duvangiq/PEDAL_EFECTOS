/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h5xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RV1_GAIN_Pin GPIO_PIN_1
#define RV1_GAIN_GPIO_Port GPIOC
#define RV2_TONE_Pin GPIO_PIN_2
#define RV2_TONE_GPIO_Port GPIOC
#define RV3_LEVEL_Pin GPIO_PIN_3
#define RV3_LEVEL_GPIO_Port GPIOC
#define GUITAR_IN_Pin GPIO_PIN_0
#define GUITAR_IN_GPIO_Port GPIOA
#define HC05_RX_Pin GPIO_PIN_2
#define HC05_RX_GPIO_Port GPIOA
#define HC05_TX_Pin GPIO_PIN_3
#define HC05_TX_GPIO_Port GPIOA
#define AUDIO_OUT_Pin GPIO_PIN_4
#define AUDIO_OUT_GPIO_Port GPIOA
#define FS_NEXT_Pin GPIO_PIN_4
#define FS_NEXT_GPIO_Port GPIOC
#define FS_PREV_Pin GPIO_PIN_5
#define FS_PREV_GPIO_Port GPIOC
#define FS_BYPASS_Pin GPIO_PIN_0
#define FS_BYPASS_GPIO_Port GPIOB
#define RELAY_CTRL_Pin GPIO_PIN_1
#define RELAY_CTRL_GPIO_Port GPIOB
#define LEDS_WS2812_Pin GPIO_PIN_8
#define LEDS_WS2812_GPIO_Port GPIOA
#define I2C1_SCL_Pin GPIO_PIN_6
#define I2C1_SCL_GPIO_Port GPIOB
#define I2C1_SDA_Pin GPIO_PIN_7
#define I2C1_SDA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
