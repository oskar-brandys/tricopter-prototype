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
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
/* USER CODE BEGIN ET */

typedef enum
{
    TRICOPTER_MODE_STANDBY = 0U,
    TRICOPTER_MODE_OPEN_LOOP,
    TRICOPTER_MODE_CLOSED_LOOP_1,
    TRICOPTER_MODE_CLOSED_LOOP_2

} TricopterMode;


typedef enum
{
    TRICOPTER_DISARMED = 0U,
    TRICOPTER_ARMED

} TricopterArmState;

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
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define ADC1_IN10_BATT_VOLTAGE_Pin GPIO_PIN_0
#define ADC1_IN10_BATT_VOLTAGE_GPIO_Port GPIOC
#define UART4_TX_ESC_Pin GPIO_PIN_0
#define UART4_TX_ESC_GPIO_Port GPIOA
#define UART4_RX_ESC_Pin GPIO_PIN_1
#define UART4_RX_ESC_GPIO_Port GPIOA
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define SERVO_PWM_Pin GPIO_PIN_6
#define SERVO_PWM_GPIO_Port GPIOA
#define USART3_RX_ESP_Pin GPIO_PIN_5
#define USART3_RX_ESP_GPIO_Port GPIOC
#define USART3_TX_ESP_Pin GPIO_PIN_10
#define USART3_TX_ESP_GPIO_Port GPIOB
#define KILL_SWITCH_Pin GPIO_PIN_8
#define KILL_SWITCH_GPIO_Port GPIOC
#define KILL_SWITCH_EXTI_IRQn EXTI9_5_IRQn
#define CMD_ACK_Pin GPIO_PIN_9
#define CMD_ACK_GPIO_Port GPIOC
#define ESC_DSHOT_M1_Pin GPIO_PIN_8
#define ESC_DSHOT_M1_GPIO_Port GPIOA
#define ESC_DSHOT_M2_Pin GPIO_PIN_9
#define ESC_DSHOT_M2_GPIO_Port GPIOA
#define ESC_DSHOT_M3_Pin GPIO_PIN_10
#define ESC_DSHOT_M3_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB
#define I2C1_SCL_IMU_Pin GPIO_PIN_8
#define I2C1_SCL_IMU_GPIO_Port GPIOB
#define I2C1_SDA_IMU_Pin GPIO_PIN_9
#define I2C1_SDA_IMU_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
