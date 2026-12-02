/*
 * iac_controller.h
 *
 *  Created on: 2 de dez. de 2026
 *      Author: Matheus Markies
 */

#ifndef INC_IAC_CONTROLLER_H_
#define INC_IAC_CONTROLLER_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

extern TIM_HandleTypeDef htim16;

#define FUEL_PUMP_TIM_HANDLE     		(&htim16)
#define FUEL_PUMP_TIM_INSTANCE   		TIM16
#define FUEL_PUMP_TIM_CHANNEL    		TIM_CHANNEL_1
#define FUEL_PUMP_TIM_ACTIVE_CHANNEL 	HAL_TIM_ACTIVE_CHANNEL_1

#endif /* INC_IAC_CONTROLLER_H_ */
