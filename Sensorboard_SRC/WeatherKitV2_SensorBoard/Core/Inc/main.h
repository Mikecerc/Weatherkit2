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
#include "stm32u0xx_hal.h"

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
#define Navigation_Button_Pin GPIO_PIN_15
#define Navigation_Button_GPIO_Port GPIOC
#define LORA_RST_Pin GPIO_PIN_0
#define LORA_RST_GPIO_Port GPIOA
#define LORA_CS_Pin GPIO_PIN_4
#define LORA_CS_GPIO_Port GPIOA
#define LORA_SCK_Pin GPIO_PIN_5
#define LORA_MOSI_Pin GPIO_PIN_6
#define LORA_MISO_Pin GPIO_PIN_7
#define LightningIRQ_Pin GPIO_PIN_1
#define LightningIRQ_GPIO_Port GPIOB
#define Buzzer_EN_Pin GPIO_PIN_2
#define Buzzer_EN_GPIO_Port GPIOB
#define Battery_Voltage_Pin GPIO_PIN_13
#define Battery_Voltage_GPIO_Port GPIOB
#define Charger_VOUT_Pin GPIO_PIN_14
#define Charger_VOUT_GPIO_Port GPIOB
#define GPS_RST_Pin GPIO_PIN_8
#define GPS_RST_GPIO_Port GPIOA
#define OLED_RST_Pin GPIO_PIN_15
#define OLED_RST_GPIO_Port GPIOA
#define Charger_CHARGE_Pin GPIO_PIN_3
#define Charger_CHARGE_GPIO_Port GPIOB
#define Charger_PGOOD_Pin GPIO_PIN_4
#define Charger_PGOOD_GPIO_Port GPIOB
#define Red_LED_Pin GPIO_PIN_5
#define Red_LED_GPIO_Port GPIOB
#define LORA_BUSY_Pin GPIO_PIN_6
#define LORA_BUSY_GPIO_Port GPIOB
#define LORA_DIO_Pin GPIO_PIN_7
#define LORA_DIO_GPIO_Port GPIOB
#define Green_LED_Pin GPIO_PIN_3
#define Green_LED_GPIO_Port GPIOF
#define LORA_RFSW_Pin GPIO_PIN_8
#define LORA_RFSW_GPIO_Port GPIOB
#define GPS_1PPS_Pin GPIO_PIN_9
#define GPS_1PPS_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
