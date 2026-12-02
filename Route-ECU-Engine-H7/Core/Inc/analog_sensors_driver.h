/*
 * analog_sensors_driver.h
 *
 *  Created on: 2 de dez. de 2026
 *      Author: Matheus Markies
 */

#ifndef INC_ANALOG_SENSORS_DRIVER_H_
#define INC_ANALOG_SENSORS_DRIVER_H_

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define ADS8688_U6_CS_PORT                  ADC2_CS_N_GPIO_Port
#define ADS8688_U6_CS_PIN                   ADC2_CS_N_Pin
#define ADS8688_U7_CS_PORT                  ADC1_CS_N_GPIO_Port
#define ADS8688_U7_CS_PIN                   ADC1_CS_N_Pin

#define ADS8688_NUM_CHANNELS                8U
#define ADS8688_VREF                        4.096f      /* ~REFSEL = GND (Ref interna) */
#define ADS8688_RESOLUTION                  65536.0f    /* ADC SAR 16 bits */
#define ADS8688_SPI_TIMEOUT_MS              10U

/* --- comandos de operacao (MSB do frame SPI de 32 bits) --- */
#define ADS8688_CMD_NO_OP                   0x00U
#define ADS8688_CMD_STDBY                   0x82U
#define ADS8688_CMD_PWR_DN                  0x83U
#define ADS8688_CMD_RST                     0x85U
#define ADS8688_CMD_AUTO_RST                0xA0U
#define ADS8688_CMD_MAN_CH(ch)              ((uint8_t)(0xC0U + (((uint8_t)(ch) & 0x07U) << 2U)))

/* --- registradores de programa (R/W em frame SPI de 24 bits) --- */
#define ADS8688_REG_AUTO_SEQ_EN             0x01U
#define ADS8688_REG_CH_PWR_DN               0x02U
#define ADS8688_REG_FEATURE_SEL             0x03U
#define ADS8688_REG_RANGE_CH(ch)            ((uint8_t)(0x05U + ((uint8_t)(ch) & 0x07U)))

/* --- codigos de faixa de entrada (RANGE_CHn) --- */
#define ADS8688_RANGE_BIPOLAR_2_5_VREF      0x00U       /* +-10.24 V */
#define ADS8688_RANGE_BIPOLAR_1_25_VREF     0x01U       /* +-5.12 V  */
#define ADS8688_RANGE_BIPOLAR_0_625_VREF    0x02U       /* +-2.56 V  */
#define ADS8688_RANGE_UNIPOLAR_2_5_VREF     0x05U       /* 0 .. 10.24 V */
#define ADS8688_RANGE_UNIPOLAR_1_25_VREF    0x06U       /* 0 .. 5.12 V (padrao sensores 5V) */

/* --- divisor externo da bateria: R16 = 47k (VBAT_ECU -> VBAT_EXT_ADC), R17 = 10k -> GND --- */
#define VBAT_EXT_R1                         47000.0f
#define VBAT_EXT_R2                         10000.0f
#define VBAT_EXT_DIVIDER_GAIN               ((VBAT_EXT_R1 + VBAT_EXT_R2) / VBAT_EXT_R2)

typedef enum {
    U6_VBAT_EXT = 0,        /* AIN_0P: Tensao da bateria (divisor 47k/10k) */
    U6_MAP_EXT,             /* AIN_1P: Sensor MAP externo */
    U6_MAF_EXT,             /* AIN_2P: Sensor MAF externo */
    U6_FUEL_PRESS,          /* AIN_3P: Pressao de combustivel */
    U6_OIL_PRESS,           /* AIN_4P: Pressao de oleo */
    U6_TPS1,                /* AIN_5P: Borboleta TPS1 */
    U6_TPS2,                /* AIN_6P: Borboleta TPS2 */
    U6_APP1,                /* AIN_7P: Pedal acelerador APP1 */
    U6_SENSOR_COUNT
} SensorU6_t;

typedef enum {
    U7_AUX1 = 0,            /* AIN_0P: Entrada auxiliar 1 */
    U7_AUX2,                /* AIN_1P: Entrada auxiliar 2 */
    U7_AUX3,                /* AIN_2P: Entrada auxiliar 3 */
    U7_AUX4,                /* AIN_3P: Entrada auxiliar 4 */
    U7_AUX5,                /* AIN_4P: Entrada auxiliar 5 */
    U7_APP2,                /* AIN_5P: Pedal acelerador APP2 */
    U7_CJ125_UA,            /* AIN_6P: Sonda lambda CJ125 UA (bombeamento) */
    U7_CJ125_UR,            /* AIN_7P: Sonda lambda CJ125 UR (temperatura) */
    U7_SENSOR_COUNT
} SensorU7_t;

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint8_t range[ADS8688_NUM_CHANNELS];
    uint16_t raw_values[ADS8688_NUM_CHANNELS];
    float voltages[ADS8688_NUM_CHANNELS];
    uint32_t error_count;
    bool initialized;
} ADS8688_Device_t;

extern ADS8688_Device_t adc_u6;
extern ADS8688_Device_t adc_u7;

static inline float ADS8688_RawToVoltage(uint16_t raw, uint8_t range) {
    switch (range) {
        case ADS8688_RANGE_BIPOLAR_2_5_VREF:
            return ((float)raw - 32768.0f) * ((5.0f * ADS8688_VREF) / ADS8688_RESOLUTION);
        case ADS8688_RANGE_BIPOLAR_1_25_VREF:
            return ((float)raw - 32768.0f) * ((2.5f * ADS8688_VREF) / ADS8688_RESOLUTION);
        case ADS8688_RANGE_BIPOLAR_0_625_VREF:
            return ((float)raw - 32768.0f) * ((1.25f * ADS8688_VREF) / ADS8688_RESOLUTION);
        case ADS8688_RANGE_UNIPOLAR_2_5_VREF:
            return (float)raw * ((2.5f * ADS8688_VREF) / ADS8688_RESOLUTION);
        case ADS8688_RANGE_UNIPOLAR_1_25_VREF:
        default:
            return (float)raw * ((1.25f * ADS8688_VREF) / ADS8688_RESOLUTION);
    }
}


/* Inicializacao e configuracao */
HAL_StatusTypeDef ADS8688_InitDevice(ADS8688_Device_t *dev,
                                     SPI_HandleTypeDef *hspi,
                                     GPIO_TypeDef *cs_port,
                                     uint16_t cs_pin);
HAL_StatusTypeDef AnalogSensors_Init(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef AnalogSensors_SetChannelRange(ADS8688_Device_t *dev,
                                                uint8_t channel,
                                                uint8_t range);

/* Leituras individuais */
HAL_StatusTypeDef AnalogSensors_U6_ReadSensor(SensorU6_t sensor, float *voltage);
HAL_StatusTypeDef AnalogSensors_U7_ReadSensor(SensorU7_t sensor, float *voltage);

/* Varredura completa (modo AUTO_RST) */
HAL_StatusTypeDef AnalogSensors_U6_ReadAllChannels(void);
HAL_StatusTypeDef AnalogSensors_U7_ReadAllChannels(void);
HAL_StatusTypeDef AnalogSensors_ReadAll(void);

/* Conversao ratiometrica (referenciada em VSENS_GetVoltage() do MAP interno) */
float AnalogSensors_GetRatio(float sensor_voltage);
float AnalogSensors_U6_GetRatio(SensorU6_t sensor);
float AnalogSensors_U7_GetRatio(SensorU7_t sensor);

/* Auxiliares de conversao fisica e diagnostico */
float AnalogSensors_GetBatteryVoltage(void);
const char *AnalogSensors_U6_GetSensorName(SensorU6_t sensor);
const char *AnalogSensors_U7_GetSensorName(SensorU7_t sensor);

#endif /* INC_ANALOG_SENSORS_DRIVER_H_ */
