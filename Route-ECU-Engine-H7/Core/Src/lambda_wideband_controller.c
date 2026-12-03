/*
 * lambda_wideband_controller.c
 *
 *  Created on: 2 de dez. de 2026
 *      Author: Matheus Markies
 */

#include "lambda_wideband_controller.h"
#include "analog_sensors_driver.h"
#include <math.h>
#include <string.h>

LambdaSensor_t lambda_sensor = { 0 };

typedef struct {
    float ip_mA;
    float lambda;
} LSU49_Point_t;

/* Tabela Bosch LSU 4.9: Ip (mA) -> Lambda */
static const LSU49_Point_t lsu49_lut[] = {
    { -2.000f,  0.650f },
    { -1.602f,  0.700f },
    { -1.243f,  0.750f },
    { -0.927f,  0.800f },
    { -0.652f,  0.850f },
    { -0.405f,  0.900f },
    { -0.183f,  0.950f },
    { -0.106f,  0.970f },
    { -0.040f,  0.990f },
    { 0.000f,  1.003f },
    { 0.015f,  1.010f },
    { 0.097f,  1.050f },
    { 0.193f,  1.100f },
    { 0.329f,  1.179f },
    { 0.671f,  1.429f },
    { 0.938f,  1.701f },
    { 1.150f,  1.990f },
    { 1.385f,  2.434f },
    { 1.700f,  3.413f },
    { 2.000f,  5.391f },
    { 2.150f,  7.506f },
    { 2.250f, 10.119f }
};

#define LSU49_LUT_SIZE  (sizeof(lsu49_lut) / sizeof(lsu49_lut[0]))

static inline void CJ125_ResetAssert(void) {
    /* PC7 = HIGH liga Q11 -> puxa pino 8 (~RST) do CJ125 ao GND */
    HAL_GPIO_WritePin(CJ125_RST_PORT, CJ125_RST_PIN, GPIO_PIN_SET);
}

static inline void CJ125_ResetRelease(void) {
    /* PC7 = LOW desliga Q11 -> pull-up R120 sobe pino 8 (~RST) para 5V */
    HAL_GPIO_WritePin(CJ125_RST_PORT, CJ125_RST_PIN, GPIO_PIN_RESET);
}

static HAL_StatusTypeDef CJ125_Transfer16(uint16_t cmd, uint16_t *resp) {
    uint8_t tx[2] = { (uint8_t)(cmd >> 8U), (uint8_t)(cmd & 0xFFU) };
    uint8_t rx[2] = { 0U, 0U };
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(CJ125_CS_PORT, CJ125_CS_PIN, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(CJ125_SPI_HANDLE, tx, rx, 2U, CJ125_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(CJ125_CS_PORT, CJ125_CS_PIN, GPIO_PIN_SET);

    if (status == HAL_OK && resp != NULL) {
        *resp = (uint16_t)(((uint16_t)rx[0] << 8U) | (uint16_t)rx[1]);
    }
    return status;
}

static float LSU49_IpToLambda(float ip_mA) {
    if (ip_mA <= lsu49_lut[0].ip_mA) {
        return lsu49_lut[0].lambda;
    }
    if (ip_mA >= lsu49_lut[LSU49_LUT_SIZE - 1U].ip_mA) {
        return lsu49_lut[LSU49_LUT_SIZE - 1U].lambda;
    }

    for (uint32_t i = 0U; i < (LSU49_LUT_SIZE - 1U); i++) {
        if (ip_mA >= lsu49_lut[i].ip_mA && ip_mA <= lsu49_lut[i + 1U].ip_mA) {
            float t = (ip_mA - lsu49_lut[i].ip_mA) /
                      (lsu49_lut[i + 1U].ip_mA - lsu49_lut[i].ip_mA);
            return lsu49_lut[i].lambda + t * (lsu49_lut[i + 1U].lambda - lsu49_lut[i].lambda);
        }
    }

    return 1.0f;
}

HAL_StatusTypeDef Lambda_Init(float stoich_afr) {
    uint16_t resp = 0U;

    memset(&lambda_sensor, 0, sizeof(lambda_sensor));
    lambda_sensor.stoich_afr = (stoich_afr > 1.0f) ? stoich_afr : LSU_STOICH_AFR_DEFAULT;
    lambda_sensor.lambda = 1.0f;
    lambda_sensor.afr = lambda_sensor.stoich_afr;

    /* 1. Garante CS alto e tira o CJ125 do reset por hardware */
    HAL_GPIO_WritePin(CJ125_CS_PORT, CJ125_CS_PIN, GPIO_PIN_SET);
    CJ125_ResetAssert();
    HAL_Delay(5U);
    CJ125_ResetRelease();
    HAL_Delay(10U);

    /* 2. Valida comunicacao SPI2 lendo IDENT_REG (esperado 0x62 / 0x63) */
    if (CJ125_Transfer16(CJ125_CMD_IDENT_REQ, &resp) != HAL_OK) {
        return HAL_ERROR;
    }
    lambda_sensor.ident_reg = (uint8_t)(resp & 0xFFU);
    if ((lambda_sensor.ident_reg & CJ125_IDENT_MASK) != CJ125_IDENT_EXPECTED) {
        return HAL_ERROR;
    }

    /* 3. Entra em modo calibracao para ler UA_cal (~1.5 V) e UR_cal (~1.0 V) no U7 */
    if (CJ125_Transfer16(CJ125_CMD_INIT_REG1_CALIB, NULL) != HAL_OK) {
        return HAL_ERROR;
    }
    HAL_Delay(50U); /* aguarda estabilizacao do filtro RC (33 nF) */

    if (AnalogSensors_U7_ReadSensor(U7_CJ125_UA, &lambda_sensor.ua_cal_v) != HAL_OK ||
        AnalogSensors_U7_ReadSensor(U7_CJ125_UR, &lambda_sensor.ur_cal_v) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 4. Coloca o CJ125 em operacao normal com ganho V = 8 */
    if (CJ125_Transfer16(CJ125_CMD_INIT_REG1_NORMAL_V8, NULL) != HAL_OK) {
    	return HAL_ERROR;
    }

    (void)Lambda_ReadDiag(NULL);

    Heater_Init();

    lambda_sensor.initialized = 1;
    return HAL_OK;
}

HAL_StatusTypeDef Lambda_ReadDiag(uint8_t *diag_out) {
    uint16_t resp = 0U;

    if (CJ125_Transfer16(CJ125_CMD_DIAG_REQ, &resp) != HAL_OK) {
        return HAL_ERROR;
    }

    lambda_sensor.diag_reg = (uint8_t)(resp & 0xFFU);
    if (diag_out != NULL) {
        *diag_out = lambda_sensor.diag_reg;
    }

    return HAL_OK;
}

void Lambda_Update(void) {
    if (!lambda_sensor.initialized) {
        return;
    }

    lambda_sensor.ua_v = adc_u7.voltages[U7_CJ125_UA];
    lambda_sensor.ur_v = adc_u7.voltages[U7_CJ125_UR];

    /* Converte UA em corrente de bombeamento Ip (mA): Ip = (UA - UA_cal) / (V * R84) */
    lambda_sensor.ip_mA = ((lambda_sensor.ua_v - lambda_sensor.ua_cal_v) /
                           (LSU_AMP_GAIN * LSU_SHUNT_RESISTOR_OHM)) * 1000.0f;

    /* Interpola Ip -> Lambda e AFR */
    lambda_sensor.lambda = LSU49_IpToLambda(lambda_sensor.ip_mA);
    lambda_sensor.afr = lambda_sensor.lambda * lambda_sensor.stoich_afr;

    if (!Heater_CheckDiag()) {
        return;
    }

    Heater_Update();
}

float Lambda_GetValue(void) { return lambda_sensor.lambda; }
float Lambda_GetAFR(void)   { return lambda_sensor.afr; }

void Heater_Init(void){
    heater.pwm_current_duty_pct = 0.0f;
    heater.voltage_rms = 0.0f;
    heater.state = OFF;
    heater.event_time_snapshot = 0;

    HAL_TIM_PWM_Start(LSU_HEATER_PWM_TIM_HANDLE, LSU_HEATER_PWM_TIM_CHANNEL);

    Heater_SetDutyPct(0.0f);
}

uint8_t Heater_CheckDiag(void)
{
    uint8_t diag_byte = 0U;

    if (heater.fault_latched) {
        Heater_SetDutyPct(0.0f);
        return 0;
    }

    /* 1. Le o byte DIAG_REG (0x7800) via SPI2 */
    if (Lambda_ReadDiag(&diag_byte) != HAL_OK) {
        if (heater.fault_count < HEATER_FAULT_LIMIT) {
        	heater.fault_count++;
        }
    } else {
        /* 2. Isola os 2 bits mais significativos: bits [7:6] = Ext. heater */
    	heater.diag_status = (HeaterDiag_t)((diag_byte >> 6U) & 0x03U);

        if (heater.diag_status == HEATER_DIAG_OK) {
        	heater.fault_count = 0U;
            return 1;
        }

        if (heater.fault_count < HEATER_FAULT_LIMIT) {
        	heater.fault_count++;
        }
    }

    if (heater.fault_count >= HEATER_FAULT_LIMIT) {
    	heater.state = OFF;
    	heater.voltage_rms = 0.0f;
        Heater_SetDutyPct(0.0f);
        return 0;
    }

    return 1;
}

void Heater_ClearFault(void)
{
    uint8_t dummy = 0U;

    heater.fault_count = 0U;
    heater.fault_latched = false;
    heater.diag_status = HEATER_DIAG_OK;

    /* Uma leitura limpa bits antigos gravados no latch do CJ125 (nota d, pag. 6) */
    (void)Lambda_ReadDiag(&dummy);
}

void Heater_SetDutyPct(float duty_pct){
    if (!heater.state != OFF) duty_pct = 0.0f;
    if (duty_pct < 0.0f)        duty_pct = 0.0f;
    if (duty_pct > 100.0f)      duty_pct = 100.0f;

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(LSU_HEATER_PWM_TIM_HANDLE);
    uint32_t ccr = (uint32_t)((duty_pct * (float)(arr + 1U)) / 100.0f);

    __HAL_TIM_SET_COMPARE(LSU_HEATER_PWM_TIM_HANDLE, LSU_HEATER_PWM_TIM_CHANNEL, ccr);
    heater.pwm_current_duty_pct = duty_pct;
}

// P = D * (Vbat^2/R) -> P = VRMS^2/R -> D = (VRMS/Vbat)^2
void Heater_SetHeaterPower(float vrms){
	AnalogSensors_U6_ReadSensor(U6_VBAT_EXT, NULL);
	float vbat = AnalogSensors_GetBatteryVoltage();

    if (!heater.state != OFF || vrms <= 0.0f || vbat < HEATER_MIN_V) {
    	heater.voltage_rms = 0.0f;
        Heater_SetDutyPct(0.0f);
        return;
    }

    if (vrms > HEATER_MAX_V) {
    	vrms = HEATER_MAX_V;
    }

	float ratio = vrms/vbat;
	float D = ratio*ratio;

	heater.voltage_rms = vrms;

	Heater_SetDutyPct(D * 100.0f);
}

void Heater_Update(void)
{
    if (ckp_sensor.rpm < 300.0f) {
        heater.state = OFF;
        heater.voltage_rms = 0.0f;
        heater.event_time_snapshot = 0U;
        Heater_SetDutyPct(0.0f);
        return;
    }

    uint32_t now = HAL_GetTick();

    switch (heater.state) {
        case OFF:
            heater.state = CONDENSATION;
            heater.event_time_snapshot = now;
            Heater_SetHeaterPower(HEATER_CONDENSATION_V);
            break;

        case CONDENSATION:
            Heater_SetHeaterPower(HEATER_CONDENSATION_V);
            if ((now - heater.event_time_snapshot) >= (HEATER_DEFAULT_CONDENSATION_TIME_S * 1000U)) {
                heater.state = RAMP;
                heater.event_time_snapshot = now;
                Heater_SetHeaterPower(HEATER_RAMP_START_V);
            }
            break;

        case RAMP: {
            float ramp_s = (float)(now - heater.event_time_snapshot) / 1000.0f;
            float target_v = HEATER_RAMP_START_V + (HEATER_RAMP_RATE_Vs * ramp_s);

            if (target_v >= HEATER_NORMAL_V) {
                target_v = HEATER_NORMAL_V;
            }

            Heater_SetHeaterPower(target_v);

            if (lambda_sensor.ur_v <= (lambda_sensor.ur_cal_v + 0.25f)) {
                heater.state = NORMAL;
            }
            break;
        }

        case NORMAL:
            break;

        default:
            heater.state = OFF;
            Heater_SetDutyPct(0.0f);
            break;
    }
}
