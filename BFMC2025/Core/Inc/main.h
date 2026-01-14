/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "stm32f4xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define USER_BUTTON_Pin GPIO_PIN_13
#define USER_BUTTON_GPIO_Port GPIOC
#define USER_BUTTON_EXTI_IRQn EXTI15_10_IRQn
#define MOTOR_DIR_Pin GPIO_PIN_2
#define MOTOR_DIR_GPIO_Port GPIOC
#define STATUS_LED_Pin GPIO_PIN_3
#define STATUS_LED_GPIO_Port GPIOC
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define HEADLIGHT_PWM_Pin GPIO_PIN_6
#define HEADLIGHT_PWM_GPIO_Port GPIOA
#define VL53L1X_2_INT_Pin GPIO_PIN_1
#define VL53L1X_2_INT_GPIO_Port GPIOB
#define VL53L1X_2_INT_EXTI_IRQn EXTI1_IRQn
#define VL53L1X_2_SHUT_Pin GPIO_PIN_2
#define VL53L1X_2_SHUT_GPIO_Port GPIOB
#define VL53L1X_1_INT_Pin GPIO_PIN_12
#define VL53L1X_1_INT_GPIO_Port GPIOB
#define VL53L1X_1_INT_EXTI_IRQn EXTI15_10_IRQn
#define VL53L1X_3_SHUT_Pin GPIO_PIN_15
#define VL53L1X_3_SHUT_GPIO_Port GPIOB
#define BNO055_RST_Pin GPIO_PIN_8
#define BNO055_RST_GPIO_Port GPIOC
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define GPIO_PIEZO_Pin GPIO_PIN_15
#define GPIO_PIEZO_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB
#define VL53L1X_3_INT_Pin GPIO_PIN_4
#define VL53L1X_3_INT_GPIO_Port GPIOB
#define VL53L1X_3_INT_EXTI_IRQn EXTI4_IRQn
#define VL53L1X_1_SHUT_Pin GPIO_PIN_5
#define VL53L1X_1_SHUT_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
