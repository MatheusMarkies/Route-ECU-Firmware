/*
 * MAP_sensor.h
 *
 *  Created on: 10 de ago. de 2026
 *      Author: Matheus Markies
 */

#ifndef INC_INTERNAL_MAP_SENSOR_H_
#define INC_INTERNAL_MAP_SENSOR_H_

#include "main.h"
#include <stdbool.h>

#define MAP_ADC_RESOLUTION      16

#if   (MAP_ADC_RESOLUTION == 16)
  #define MAP_ADC_MAX           65535.0f
#elif (MAP_ADC_RESOLUTION == 14)
  #define MAP_ADC_MAX           16383.0f
#elif (MAP_ADC_RESOLUTION == 12)
  #define MAP_ADC_MAX           4095.0f
#else
  #error "MAP_ADC_RESOLUTION invalida"
#endif

#define MAP_ADC_CHANNEL         ADC_CHANNEL_11          /* PC1 - Internal_MAP */
#define MAP_ADC_SAMPLETIME      ADC_SAMPLETIME_64CYCLES_5
#define MAP_VREF                3.3f

#define MAP_R1                  5600.0f
#define MAP_R2                  10000.0f
#define MAP_DIVIDER_FACTOR      (MAP_R2 / (MAP_R1 + MAP_R2))

/* --- medicao de V5V0_SENS (VSENS_MCU_ADC) --- */
#define VSENS_ADC_CHANNEL       ADC_CHANNEL_10          /* PC0 - VSENS_MCU_ADC */
#define VSENS_ADC_SAMPLETIME    ADC_SAMPLETIME_64CYCLES_5
#define VSENS_R1                10000.0f                /* R2: V5V0_SENS -> VSENS */
#define VSENS_R2                10000.0f                /* R3: VSENS -> GND */
#define VSENS_DIVIDER_GAIN      ((VSENS_R1 + VSENS_R2) / VSENS_R2)
#define VSENS_MIN_V             4.0f
#define VSENS_MAX_V             6.0f
#define VSENS_EMA_ALPHA         0.2f

#define MAP_SENSOR_A            0.004000f
#define MAP_SENSOR_B           -0.040000f
#define MAP_SUPPLY_NOMINAL      5.1f

/* datasheet: 20 a 250 KPa
 * 1 atm = 101,325 KPa
 * Atm range ratio 2,46 (AT SEA LEVEL)
 * Turbo Pressure Limit: +2,492595 bar (AT SEA LEVEL)
 * */
#define MAP_MIN_KPA             18.0f
#define MAP_MAX_KPA             255.0f

/* Deteccao de chicote: raw colado nos trilhos = fio aberto ou em curto */
#define MAP_RAW_OPEN            ((uint16_t)(MAP_ADC_MAX * 0.02f))
#define MAP_RAW_SHORT           ((uint16_t)(MAP_ADC_MAX * 0.98f))

#define MAP_FAULT_LIMIT         5           /* leituras ruins ate marcar falha */
#define MAP_CAL_SAMPLES         32          /* amostras por ponto de calibracao */
#define MAP_CYCLE_ALPHA         0.30f       /* EMA entre ciclos de 720 graus   */
#define MAP_DEFAULT_BARO        101.3f      /* fallback ao nivel do mar        */

typedef struct {
	float pressure;                 /* kPa */
	uint16_t raw_adc;
} MAP_Calibration_t;

typedef struct {
	/* leitura instantanea */
	float pressure;                 /* kPa da ultima conversao valida */
	uint16_t raw_adc;

	/* leitura sincronizada com o ciclo do motor */
	float pressure_cycle;           /* kPa, media filtrada do ultimo ciclo */
	float accumulator;
	uint16_t samples;

	/* barometrica aprendida com o motor parado */
	float baro;

	/* reta de conversao: kPa por LSB */
	float linear_cte;

	MAP_Calibration_t calL;
	MAP_Calibration_t calH;

	/* diagnostico */
	bool valid;
	uint16_t fault_count;
} MAP_t;

extern MAP_t map;

void MAP_Init(void);
void MAP_LoadDefaultCurve(void);

uint16_t MAP_ReadRaw(void);
bool MAP_Update(void);
float MAP_PressureFromRaw(uint16_t raw);

void MAP_OnCrankTooth(void);
void MAP_OnCycleComplete(void);

float MAP_GetPressure(void);            /* kPa do ciclo */
float MAP_GetInstant(void);             /* kPa instantaneo */
bool MAP_IsValid(void);
bool MAP_IsBusy(void);

/* --- calibracao --- */
bool MAP_LearnBaro(float known_kPa);    /* motor parado: desloca a reta        */
bool MAP_Calibrate_High(float known_kPa); /* segundo ponto: recalcula o ganho  */
void MAP_SetSupplyVoltage(float volts); /* compensacao ratiometrica            */

/* --- medicao de VSENS (PC0 / ADC1_INP10) --- */
uint16_t VSENS_ReadRaw(void);           /* leitura bloqueante (main / idle)    */
bool VSENS_Update(void);                /* le e atualiza tensao de referencia  */
void VSENS_RequestAsync(void);          /* agenda leitura no proximo dente CKP */
float VSENS_GetVoltage(void);           /* retorna V5V0_SENS filtrada (V)      */
uint16_t VSENS_GetRaw(void);            /* ultimo valor bruto de 16 bits       */
bool VSENS_IsValid(void);               /* true se ultima leitura foi valida   */

#endif /* INC_INTERNAL_MAP_SENSOR_H_ */
