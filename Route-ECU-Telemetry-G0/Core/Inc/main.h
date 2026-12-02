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
#include "stm32g0xx_hal.h"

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
#define UART2_RX_Pin GPIO_PIN_11
#define UART2_RX_GPIO_Port GPIOC
#define CAN_CTRL_CS_N_Pin GPIO_PIN_0
#define CAN_CTRL_CS_N_GPIO_Port GPIOC
#define CAN_CTRL_INT_N_Pin GPIO_PIN_1
#define CAN_CTRL_INT_N_GPIO_Port GPIOC
#define CAN_CTRL_INT_N_EXTI_IRQn EXTI0_1_IRQn
#define WHEEL_FL_MCU_Pin GPIO_PIN_0
#define WHEEL_FL_MCU_GPIO_Port GPIOA
#define WHEEL_FR_MCU_Pin GPIO_PIN_1
#define WHEEL_FR_MCU_GPIO_Port GPIOA
#define WHEEL_RL_MCU_Pin GPIO_PIN_2
#define WHEEL_RL_MCU_GPIO_Port GPIOA
#define WHEEL_RR_MCU_Pin GPIO_PIN_3
#define WHEEL_RR_MCU_GPIO_Port GPIOA
#define EGT_CS_N_Pin GPIO_PIN_4
#define EGT_CS_N_GPIO_Port GPIOA
#define SPI_AUX_SCK_Pin GPIO_PIN_5
#define SPI_AUX_SCK_GPIO_Port GPIOA
#define SPI_AUX_MISO_Pin GPIO_PIN_6
#define SPI_AUX_MISO_GPIO_Port GPIOA
#define SPI_AUX_MOSI_Pin GPIO_PIN_7
#define SPI_AUX_MOSI_GPIO_Port GPIOA
#define EGT_DRDY_N_Pin GPIO_PIN_4
#define EGT_DRDY_N_GPIO_Port GPIOC
#define EGT_DRDY_N_EXTI_IRQn EXTI4_15_IRQn
#define EGT_FAULT_N_Pin GPIO_PIN_5
#define EGT_FAULT_N_GPIO_Port GPIOC
#define EGT_FAULT_N_EXTI_IRQn EXTI4_15_IRQn
#define I2C2_SCL_Pin GPIO_PIN_10
#define I2C2_SCL_GPIO_Port GPIOB
#define I2C2_SDA_Pin GPIO_PIN_11
#define I2C2_SDA_GPIO_Port GPIOB
#define MCU_COM_NSS_Pin GPIO_PIN_12
#define MCU_COM_NSS_GPIO_Port GPIOB
#define SPI_MCU_COM_SCK_Pin GPIO_PIN_13
#define SPI_MCU_COM_SCK_GPIO_Port GPIOB
#define SPI_MCU_COM_MISO_Pin GPIO_PIN_14
#define SPI_MCU_COM_MISO_GPIO_Port GPIOB
#define SPI_MCU_COM_MOSI_Pin GPIO_PIN_15
#define SPI_MCU_COM_MOSI_GPIO_Port GPIOB
#define NEUTRAL_SW_N_Pin GPIO_PIN_6
#define NEUTRAL_SW_N_GPIO_Port GPIOC
#define MCU_COM_SYNC_IRQ_Pin GPIO_PIN_7
#define MCU_COM_SYNC_IRQ_GPIO_Port GPIOC
#define TEMP_ADC_ALERT_Pin GPIO_PIN_8
#define TEMP_ADC_ALERT_GPIO_Port GPIOC
#define TEMP_ADC_ALERT_EXTI_IRQn EXTI4_15_IRQn
#define CAN_CTRL_INT0_N_Pin GPIO_PIN_0
#define CAN_CTRL_INT0_N_GPIO_Port GPIOD
#define CAN_CTRL_INT0_N_EXTI_IRQn EXTI0_1_IRQn
#define CAN_CTRL_INT1_N_Pin GPIO_PIN_2
#define CAN_CTRL_INT1_N_GPIO_Port GPIOD
#define CAN_CTRL_INT1_N_EXTI_IRQn EXTI2_3_IRQn
#define TEMP_SCL_Pin GPIO_PIN_8
#define TEMP_SCL_GPIO_Port GPIOB
#define TEMP_SDA_Pin GPIO_PIN_9
#define TEMP_SDA_GPIO_Port GPIOB
#define UART2_TX_Pin GPIO_PIN_10
#define UART2_TX_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
