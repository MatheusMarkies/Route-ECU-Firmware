/*
 * fuel_pump_controller.h
 *
 *  Created on: 2 de dez. de 2026
 *      Author: Matheus Markies
 */

#ifndef INC_FUEL_PUMP_CONTROLLER_H_
#define INC_FUEL_PUMP_CONTROLLER_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define FUEL_PUMP_PWM_FREQ_HZ    		500U
#define FUEL_PUMP_PWM_MIN_PCT    		35U
#define FUEL_PUMP_PWM_MAX_PCT    		100U

extern TIM_HandleTypeDef htim3;

#define FUEL_PUMP_TIM_HANDLE     		(&htim3)
#define FUEL_PUMP_TIM_INSTANCE   		TIM3
#define FUEL_PUMP_TIM_CHANNEL    		TIM_CHANNEL_2
#define FUEL_PUMP_TIM_ACTIVE_CHANNEL 	HAL_TIM_ACTIVE_CHANNEL_2

typedef struct {

	float fuel_rail_pressure_setpoint_bar = 2; //target rail pressure (bar)
	float fuel_rail_pressure_bar = 0; //current pressure in rail (bar)
	float fuel_rail_pressure_error_bar = 0; //target - current (bar)

} FUEL_Pressure;

typedef struct {

	FUEL_Pressure pressure;
	float pwm_current_duty_pct = 100;  //%

	uint8_t fuel_pump_controll_mode = 1;    /* 0 = Always active | 1 = Closed-loop setpoint */
	uint8_t is_enabled;

} FUEL_Pump;

extern FUEL_Pump pump;

HAL_StatusTypeDef FuelPump_Init(uint8_t controll_mode);
void FuelPump_SetDutyPct(float duty_pct);
void FuelPump_Stop(void);

#endif /* INC_FUEL_PUMP_CONTROLLER_H_ */
