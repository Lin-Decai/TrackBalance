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
#include "stm32f1xx_hal.h"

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
#define LED_STATUS_Pin GPIO_PIN_13
#define LED_STATUS_GPIO_Port GPIOC
#define ENCODER_L_B_Pin GPIO_PIN_0
#define ENCODER_L_B_GPIO_Port GPIOA
#define ENCODER_L_A_Pin GPIO_PIN_1
#define ENCODER_L_A_GPIO_Port GPIOA
#define ENCODER_R_B_Pin GPIO_PIN_6
#define ENCODER_R_B_GPIO_Port GPIOA
#define ENCODER_R_A_Pin GPIO_PIN_7
#define ENCODER_R_A_GPIO_Port GPIOA
#define SENSOR1_Pin GPIO_PIN_11
#define SENSOR1_GPIO_Port GPIOB
#define SENSOR2_Pin GPIO_PIN_12
#define SENSOR2_GPIO_Port GPIOB
#define SENSOR3_Pin GPIO_PIN_13
#define SENSOR3_GPIO_Port GPIOB
#define SENSOR4_Pin GPIO_PIN_14
#define SENSOR4_GPIO_Port GPIOB
#define SENSOR5_Pin GPIO_PIN_15
#define SENSOR5_GPIO_Port GPIOB
#define MOTOR_L_IN2_Pin GPIO_PIN_8
#define MOTOR_L_IN2_GPIO_Port GPIOA
#define MOTOR_L_IN1_Pin GPIO_PIN_9
#define MOTOR_L_IN1_GPIO_Port GPIOA
#define MOTOR_R_IN2_Pin GPIO_PIN_10
#define MOTOR_R_IN2_GPIO_Port GPIOA
#define MOTOR_R_IN1_Pin GPIO_PIN_11
#define MOTOR_R_IN1_GPIO_Port GPIOA
#define IMU_INT_Pin GPIO_PIN_5
#define IMU_INT_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
