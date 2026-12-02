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
#include "stm32h7xx_hal.h"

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
#define SPI_MCU_COM_SCK_Pin GPIO_PIN_2
#define SPI_MCU_COM_SCK_GPIO_Port GPIOE
#define PWM3_LEVEL_SEL_Pin GPIO_PIN_3
#define PWM3_LEVEL_SEL_GPIO_Port GPIOE
#define MCU_COM_NSS_Pin GPIO_PIN_4
#define MCU_COM_NSS_GPIO_Port GPIOE
#define SPI_MCU_COM_MISO_Pin GPIO_PIN_5
#define SPI_MCU_COM_MISO_GPIO_Port GPIOE
#define SPI_MCU_COM_MOSI_Pin GPIO_PIN_6
#define SPI_MCU_COM_MOSI_GPIO_Port GPIOE
#define VSENS_MCU_ADC_Pin GPIO_PIN_0
#define VSENS_MCU_ADC_GPIO_Port GPIOC
#define MAP_INT_ADC_Pin GPIO_PIN_1
#define MAP_INT_ADC_GPIO_Port GPIOC
#define INJ1_CMD_Pin GPIO_PIN_0
#define INJ1_CMD_GPIO_Port GPIOA
#define INJ2_CMD_Pin GPIO_PIN_1
#define INJ2_CMD_GPIO_Port GPIOA
#define INJ3_CMD_Pin GPIO_PIN_2
#define INJ3_CMD_GPIO_Port GPIOA
#define INJ4_CMD_Pin GPIO_PIN_3
#define INJ4_CMD_GPIO_Port GPIOA
#define SPI_ADC_SCK_Pin GPIO_PIN_5
#define SPI_ADC_SCK_GPIO_Port GPIOA
#define SPI_ADC_MISO_Pin GPIO_PIN_6
#define SPI_ADC_MISO_GPIO_Port GPIOA
#define SPI_ADC_MOSI_Pin GPIO_PIN_7
#define SPI_ADC_MOSI_GPIO_Port GPIOA
#define ADC1_CS_N_Pin GPIO_PIN_4
#define ADC1_CS_N_GPIO_Port GPIOC
#define ADC2_CS_N_Pin GPIO_PIN_5
#define ADC2_CS_N_GPIO_Port GPIOC
#define CKP_SRC_SEL_Pin GPIO_PIN_1
#define CKP_SRC_SEL_GPIO_Port GPIOB
#define CMP_SRC_SEL_Pin GPIO_PIN_2
#define CMP_SRC_SEL_GPIO_Port GPIOB
#define PWM4_LEVEL_SEL_Pin GPIO_PIN_7
#define PWM4_LEVEL_SEL_GPIO_Port GPIOE
#define IGN1_CMD_Pin GPIO_PIN_9
#define IGN1_CMD_GPIO_Port GPIOE
#define IGN2_CMD_Pin GPIO_PIN_11
#define IGN2_CMD_GPIO_Port GPIOE
#define IGN3_CMD_Pin GPIO_PIN_13
#define IGN3_CMD_GPIO_Port GPIOE
#define IGN4_CMD_Pin GPIO_PIN_14
#define IGN4_CMD_GPIO_Port GPIOE
#define CKP_MCU_Pin GPIO_PIN_10
#define CKP_MCU_GPIO_Port GPIOB
#define CMP_MCU_Pin GPIO_PIN_11
#define CMP_MCU_GPIO_Port GPIOB
#define CJ125_CS_MCU_N_Pin GPIO_PIN_12
#define CJ125_CS_MCU_N_GPIO_Port GPIOB
#define CJ125_SCK_MCU_Pin GPIO_PIN_13
#define CJ125_SCK_MCU_GPIO_Port GPIOB
#define CJ125_MISO_MCU_Pin GPIO_PIN_14
#define CJ125_MISO_MCU_GPIO_Port GPIOB
#define CJ125_MOSI_MCU_Pin GPIO_PIN_15
#define CJ125_MOSI_MCU_GPIO_Port GPIOB
#define UART1_TX_Pin GPIO_PIN_8
#define UART1_TX_GPIO_Port GPIOD
#define UART1_RX_Pin GPIO_PIN_9
#define UART1_RX_GPIO_Port GPIOD
#define RELAY2_CMD_Pin GPIO_PIN_10
#define RELAY2_CMD_GPIO_Port GPIOD
#define PWM1_CMD_Pin GPIO_PIN_12
#define PWM1_CMD_GPIO_Port GPIOD
#define PWM2_CMD_Pin GPIO_PIN_13
#define PWM2_CMD_GPIO_Port GPIOD
#define PWM3_CMD_Pin GPIO_PIN_14
#define PWM3_CMD_GPIO_Port GPIOD
#define PWM4_CMD_Pin GPIO_PIN_15
#define PWM4_CMD_GPIO_Port GPIOD
#define ETC_EN_IN1_Pin GPIO_PIN_6
#define ETC_EN_IN1_GPIO_Port GPIOC
#define CJ125_RST_COM_Pin GPIO_PIN_7
#define CJ125_RST_COM_GPIO_Port GPIOC
#define SD_D0_Pin GPIO_PIN_8
#define SD_D0_GPIO_Port GPIOC
#define SD_D1_Pin GPIO_PIN_9
#define SD_D1_GPIO_Port GPIOC
#define SD_D2_Pin GPIO_PIN_10
#define SD_D2_GPIO_Port GPIOC
#define SD_D3_Pin GPIO_PIN_11
#define SD_D3_GPIO_Port GPIOC
#define SD_CLK_Pin GPIO_PIN_12
#define SD_CLK_GPIO_Port GPIOC
#define ETC_FAULT_N_Pin GPIO_PIN_0
#define ETC_FAULT_N_GPIO_Port GPIOD
#define ETC_FAULT_N_EXTI_IRQn EXTI0_IRQn
#define IAC_STATUS_MCU_Pin GPIO_PIN_1
#define IAC_STATUS_MCU_GPIO_Port GPIOD
#define SD_CMD_Pin GPIO_PIN_2
#define SD_CMD_GPIO_Port GPIOD
#define IGN_SW_N_Pin GPIO_PIN_3
#define IGN_SW_N_GPIO_Port GPIOD
#define MCU_COM_SYNC_IRQ_Pin GPIO_PIN_4
#define MCU_COM_SYNC_IRQ_GPIO_Port GPIOD
#define MCU_COM_SYNC_IRQ_EXTI_IRQn EXTI4_IRQn
#define ETC_PH_IN2_Pin GPIO_PIN_5
#define ETC_PH_IN2_GPIO_Port GPIOD
#define ETC_SLEEP_N_Pin GPIO_PIN_6
#define ETC_SLEEP_N_GPIO_Port GPIOD
#define RELAY1_CMD_Pin GPIO_PIN_7
#define RELAY1_CMD_GPIO_Port GPIOD
#define AUX_RESET_CMD_Pin GPIO_PIN_4
#define AUX_RESET_CMD_GPIO_Port GPIOB
#define I2C1_SCL_Pin GPIO_PIN_6
#define I2C1_SCL_GPIO_Port GPIOB
#define I2C1_SDA_Pin GPIO_PIN_7
#define I2C1_SDA_GPIO_Port GPIOB
#define IAC_CMD_Pin GPIO_PIN_8
#define IAC_CMD_GPIO_Port GPIOB
#define LSU_HEATER_PWM_Pin GPIO_PIN_9
#define LSU_HEATER_PWM_GPIO_Port GPIOB
#define PWM1_LEVEL_SEL_Pin GPIO_PIN_0
#define PWM1_LEVEL_SEL_GPIO_Port GPIOE
#define PWM2_LEVEL_SEL_Pin GPIO_PIN_1
#define PWM2_LEVEL_SEL_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
