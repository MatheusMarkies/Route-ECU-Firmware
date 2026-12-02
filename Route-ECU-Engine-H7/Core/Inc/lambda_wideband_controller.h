/*
 * lambda_wideband_controller.h
 *
 *  Created on: 2 de dez. de 2026
 *      Author: Matheus Markies
 */

#ifndef INC_LAMBDA_WIDEBAND_CONTROLLER_H_
#define INC_LAMBDA_WIDEBAND_CONTROLLER_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

extern TIM_HandleTypeDef htim17;

#define LSU_HEATER_PWM_TIM_HANDLE     		(&htim17)
#define LSU_HEATER_PWM_TIM_INSTANCE   		TIM17
#define LSU_HEATER_PWM_TIM_CHANNEL    		TIM_CHANNEL_1
#define LSU_HEATER_PWM_TIM_ACTIVE_CHANNEL 	HAL_TIM_ACTIVE_CHANNEL_1

#endif /* INC_LAMBDA_WIDEBAND_CONTROLLER_H_ */
