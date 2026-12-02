/*
 * fuel_pump_controller.c
 *
 *  Created on: 2 de dez. de 2026
 *      Author: Matheus Markies
 */

#include "fuel_pump_controller.h"

FUEL_Pump pump = {0};

HAL_StatusTypeDef FuelPump_Init(uint8_t controll_mode)
{
	pump.fuel_pump_controll_mode = controll_mode;

    pump.pressure.fuel_rail_pressure_setpoint_bar = 100.0f;
    pump.pressure.fuel_rail_pressure_bar          = 0.0f;
    pump.pressure.fuel_rail_pressure_error_bar    = 0.0f;
    pump.pwm_current_duty_pct                     = 0.0f;
    pump.is_enabled                               = false;

    __HAL_TIM_SET_COMPARE(FUEL_PUMP_TIM_HANDLE, FUEL_PUMP_TIM_CHANNEL, 0U);

    HAL_StatusTypeDef status = HAL_TIM_PWM_Start(FUEL_PUMP_TIM_HANDLE, FUEL_PUMP_TIM_CHANNEL);
    if (status != HAL_OK) {
        return status;
    }

    pump.is_enabled = 1;

#if (FUEL_PUMP_CONTROL_MODE == 0U)
    FuelPump_SetDutyPct(FUEL_PUMP_PWM_MAX_PCT);
#endif

    return HAL_OK;
}

void FuelPump_SetDutyPct(float duty_pct)
{
    if (duty_pct < FUEL_PUMP_PWM_MIN_PCT)   duty_pct = FUEL_PUMP_PWM_MIN_PCT;
    if (duty_pct > FUEL_PUMP_PWM_MAX_PCT)   duty_pct = FUEL_PUMP_PWM_MAX_PCT;

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(FUEL_PUMP_TIM_HANDLE);
    uint32_t ccr = (uint32_t)((duty_pct * (float)(arr + 1U)) / 100.0f);

    __HAL_TIM_SET_COMPARE(FUEL_PUMP_TIM_HANDLE, FUEL_PUMP_TIM_CHANNEL, ccr);
}

void FuelPump_Stop(void)
{
    pump.is_enabled = false;
    pump.pwm_current_duty_pct = 0.0f;
    __HAL_TIM_SET_COMPARE(FUEL_PUMP_TIM_HANDLE, FUEL_PUMP_TIM_CHANNEL, 0U);
}
