/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#define IN0_Pin GPIO_PIN_13
#define IN0_GPIO_Port GPIOC
#define IN2_Pin GPIO_PIN_14
#define IN2_GPIO_Port GPIOC
#define IN4_Pin GPIO_PIN_15
#define IN4_GPIO_Port GPIOC
#define IN10_Pin GPIO_PIN_0
#define IN10_GPIO_Port GPIOA
#define IN12_Pin GPIO_PIN_1
#define IN12_GPIO_Port GPIOA
#define IN14_Pin GPIO_PIN_2
#define IN14_GPIO_Port GPIOA
#define IN15_Pin GPIO_PIN_3
#define IN15_GPIO_Port GPIOA
#define IN13_Pin GPIO_PIN_4
#define IN13_GPIO_Port GPIOA
#define IN11_Pin GPIO_PIN_5
#define IN11_GPIO_Port GPIOA
#define IN9_Pin GPIO_PIN_6
#define IN9_GPIO_Port GPIOA
#define IN7_Pin GPIO_PIN_7
#define IN7_GPIO_Port GPIOA
#define IN5_Pin GPIO_PIN_0
#define IN5_GPIO_Port GPIOB
#define IN3_Pin GPIO_PIN_1
#define IN3_GPIO_Port GPIOB
#define IN1_Pin GPIO_PIN_10
#define IN1_GPIO_Port GPIOB
#define OUT15_Pin GPIO_PIN_11
#define OUT15_GPIO_Port GPIOB
#define OUT13_Pin GPIO_PIN_12
#define OUT13_GPIO_Port GPIOB
#define OUT11_Pin GPIO_PIN_13
#define OUT11_GPIO_Port GPIOB
#define OUT9_Pin GPIO_PIN_14
#define OUT9_GPIO_Port GPIOB
#define OUT7_Pin GPIO_PIN_15
#define OUT7_GPIO_Port GPIOB
#define OUT5_Pin GPIO_PIN_8
#define OUT5_GPIO_Port GPIOA
#define OUT3_Pin GPIO_PIN_11
#define OUT3_GPIO_Port GPIOA
#define OUT1_Pin GPIO_PIN_12
#define OUT1_GPIO_Port GPIOA
#define OUT14_Pin GPIO_PIN_15
#define OUT14_GPIO_Port GPIOA
#define OUT12_Pin GPIO_PIN_3
#define OUT12_GPIO_Port GPIOB
#define OUT10_Pin GPIO_PIN_4
#define OUT10_GPIO_Port GPIOB
#define OUT8_Pin GPIO_PIN_5
#define OUT8_GPIO_Port GPIOB
#define OUT6_Pin GPIO_PIN_6
#define OUT6_GPIO_Port GPIOB
#define OUT4_Pin GPIO_PIN_7
#define OUT4_GPIO_Port GPIOB
#define OUT2_Pin GPIO_PIN_8
#define OUT2_GPIO_Port GPIOB
#define OUT0_Pin GPIO_PIN_9
#define OUT0_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
//--------------------------------------------------------
//INPUT DEFINDE
#define IN0 HAL_GPIO_ReadPin(IN0_GPIO_Port, IN0_Pin)
#define IN1 HAL_GPIO_ReadPin(IN1_GPIO_Port, IN1_Pin)
#define IN2 HAL_GPIO_ReadPin(IN2_GPIO_Port, IN2_Pin)
#define IN3 HAL_GPIO_ReadPin(IN3_GPIO_Port, IN3_Pin)
#define IN4 HAL_GPIO_ReadPin(IN4_GPIO_Port, IN4_Pin)
#define IN5 HAL_GPIO_ReadPin(IN5_GPIO_Port, IN5_Pin)
#define IN7 HAL_GPIO_ReadPin(IN7_GPIO_Port, IN7_Pin)
#define IN9 HAL_GPIO_ReadPin(IN9_GPIO_Port, IN9_Pin)
#define IN10 HAL_GPIO_ReadPin(IN10_GPIO_Port, IN10_Pin)
#define IN11 HAL_GPIO_ReadPin(IN11_GPIO_Port, IN11_Pin)
#define IN12 HAL_GPIO_ReadPin(IN12_GPIO_Port, IN12_Pin)
#define IN13 HAL_GPIO_ReadPin(IN13_GPIO_Port, IN13_Pin)
#define IN14 HAL_GPIO_ReadPin(IN14_GPIO_Port, IN14_Pin)
#define IN15 HAL_GPIO_ReadPin(IN15_GPIO_Port, IN15_Pin)

//--------------------------------------------------------
//OUTPUT DEFINDE
#define OUT0(x)  HAL_GPIO_WritePin(OUT0_GPIO_Port, OUT0_Pin, x)
#define OUT1(x)  HAL_GPIO_WritePin(OUT1_GPIO_Port, OUT1_Pin, x)
#define OUT2(x)  HAL_GPIO_WritePin(OUT2_GPIO_Port, OUT2_Pin, x)
#define OUT3(x)  HAL_GPIO_WritePin(OUT3_GPIO_Port, OUT3_Pin, x)
#define OUT4(x)  HAL_GPIO_WritePin(OUT4_GPIO_Port, OUT4_Pin, x)
#define OUT5(x)  HAL_GPIO_WritePin(OUT5_GPIO_Port, OUT5_Pin, x)
#define OUT6(x)  HAL_GPIO_WritePin(OUT6_GPIO_Port, OUT6_Pin, x)
#define OUT7(x)  HAL_GPIO_WritePin(OUT7_GPIO_Port, OUT7_Pin, x)
#define OUT8(x)  HAL_GPIO_WritePin(OUT8_GPIO_Port, OUT8_Pin, x)
#define OUT9(x)  HAL_GPIO_WritePin(OUT9_GPIO_Port, OUT9_Pin, x)
#define OUT10(x)  HAL_GPIO_WritePin(OUT10_GPIO_Port, OUT10_Pin, x)
#define OUT11(x)  HAL_GPIO_WritePin(OUT11_GPIO_Port, OUT11_Pin, x)
#define OUT12(x)  HAL_GPIO_WritePin(OUT12_GPIO_Port, OUT12_Pin, x)
#define OUT13(x)  HAL_GPIO_WritePin(OUT13_GPIO_Port, OUT13_Pin, x)
#define OUT14(x)  HAL_GPIO_WritePin(OUT14_GPIO_Port, OUT14_Pin, x)
#define OUT15(x)  HAL_GPIO_WritePin(OUT15_GPIO_Port, OUT15_Pin, x)
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
