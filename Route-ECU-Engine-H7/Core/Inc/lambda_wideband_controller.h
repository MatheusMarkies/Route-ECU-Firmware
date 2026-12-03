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

#include "crank_and_cam_driver.h"

/* Bosch LSU 4.9 + CJ125 */

extern TIM_HandleTypeDef htim17;
extern SPI_HandleTypeDef hspi2;

#define LSU_HEATER_PWM_TIM_HANDLE           (&htim17)
#define LSU_HEATER_PWM_TIM_INSTANCE         TIM17
#define LSU_HEATER_PWM_TIM_CHANNEL          TIM_CHANNEL_1
#define LSU_HEATER_PWM_TIM_ACTIVE_CHANNEL   HAL_TIM_ACTIVE_CHANNEL_1

#define CJ125_SPI_HANDLE                    (&hspi2)
#define CJ125_SPI_TIMEOUT_MS                10U
#define CJ125_CS_PORT                       CJ125_CS_MCU_N_GPIO_Port   /* PB12 */
#define CJ125_CS_PIN                        CJ125_CS_MCU_N_Pin

/* PC7 aciona MOSFET N Q11 que puxa U26-8 (~RST) ao GND */
#define CJ125_RST_PORT                      CJ125_RST_COM_GPIO_Port    /* PC7 */
#define CJ125_RST_PIN                       CJ125_RST_COM_Pin

#define CJ125_CMD_IDENT_REQ                 0x4800U
#define CJ125_CMD_DIAG_REQ                  0x7800U
#define CJ125_CMD_INIT_REG1_REQ             0x6C00U
#define CJ125_CMD_INIT_REG2_REQ             0x7E00U
#define CJ125_CMD_INIT_REG1_CALIB           0x569DU   /* Modo calibracao (UA/UR ref) */
#define CJ125_CMD_INIT_REG1_NORMAL_V8       0x5688U   /* Modo normal, ganho V = 8    */
#define CJ125_CMD_INIT_REG1_NORMAL_V17      0x5689U   /* Modo normal, ganho V = 17   */
#define CJ125_IDENT_MASK                    0xF8U
#define CJ125_IDENT_EXPECTED                0x60U     /* 0x62 / 0x63 conforme revisao */
#define CJ125_DIAG_OK                       0xFFU

#define LSU_SHUNT_RESISTOR_OHM              61.9f     /* R84 no ECTU.NET             */
#define LSU_AMP_GAIN                        8.0f      /* Ganho V = 8 (0x5688)        */
#define LSU_STOICH_AFR_DEFAULT              14.7f     /* 14.7 gasolina / 9.0 etanol  */
#define LSU_VBAT_MIN_V                      10.5f     /* Minimo para ligar aquecedor */

/* Janela de UR em torno de UR_cal para considerar temperatura valida */
#define LSU_UR_READY_TOLERANCE_V            0.12f
#define LSU_UR_CAL_MIN_V                    0.70f
#define LSU_UR_CAL_MAX_V                    1.35f
#define LSU_UA_CAL_MIN_V                    1.20f
#define LSU_UA_CAL_MAX_V                    1.80f

/* Heater Strategy Data_Sheet_69034379_Lambda_Sensor_LSU_4.9.pdf */
#define HEATER_MAX_V 16.5
#define HEATER_MIN_V 10.8
#define HEATER_NORMAL_V 12
#define HEATER_RAMP_START_V 8.5
#define HEATER_CONDENSATION_V 1.5
#define HEATER_RAMP_RATE_Vs 0.4
#define HEATER_DEFAULT_CONDENSATION_TIME_S 15

#define HEATER_FAULT_LIMIT  5U   /* 5 leituras seguidas com erro confirmam falha */

/* Bits [7:6] do DIAG_REG (0x78) conforme tabela da pag. 6 do datasheet CJ125 */
typedef enum {
    HEATER_DIAG_SHORT_GND  = 0x00U,  /* 00: Curto ao GND        */
    HEATER_DIAG_OPEN_LOAD  = 0x01U,  /* 01: Carga aberta / fio  */
    HEATER_DIAG_SHORT_VBAT = 0x02U,  /* 10: Curto ao VBAT       */
    HEATER_DIAG_OK         = 0x03U   /* 11: Sem falha           */
} HeaterDiag_t;

typedef struct {
	uint8_t initialized;
    uint8_t ident_reg;
    uint8_t diag_reg;
    /* Referencias medidas no modo calibracao */
    float ua_cal_v;     /* ~1.50 V (ponto estequiometrico Ip = 0 mA) */
    float ur_cal_v;     /* ~1.00 V (alvo de temperatura ~780 C)      */

    /* Leituras atuais */
    float ua_v;
    float ur_v;
    float ip_mA;
    float lambda;
    float afr;
    float stoich_afr;
} LambdaSensor_t;

extern LambdaSensor_t lambda_sensor;

typedef enum {
    OFF,
	ON,
	CONDENSATION,
	RAMP,
	NORMAL
} HeaterEvents_t;


typedef struct {

	float pwm_current_duty_pct;  //%
	float voltage_rms;

	HeaterDiag_t diag_status;
	uint8_t fault_latched;
	uint8_t fault_count;

	uint32_t event_time_snapshot;

	HeaterEvents_t state;

} LSU_HEATER;

extern LSU_HEATER heater;


HAL_StatusTypeDef Lambda_Init(float stoich_afr);
HAL_StatusTypeDef Lambda_ReadDiag(uint8_t *diag_out);
void Lambda_Update(void);
float Lambda_GetValue(void);
float Lambda_GetAFR(void);

void Heater_Init(void);
uint8_t Heater_CheckDiag(void);
void Heater_ClearFault(void);
void Heater_SetDutyPct(float duty_pct);
void Heater_SetHeaterPower(float vrms);
void Heater_Update(void);

#endif /* INC_LAMBDA_WIDEBAND_CONTROLLER_H_ */
