/*
 * analog_sensors_driver.c
 *
 *  Created on: 2 de dez. de 2026
 *      Author: Matheus Markies
 */

#include "analog_sensors_driver.h"
#include "internal_MAP_sensor.h"
#include <string.h>

ADS8688_Device_t adc_u6 = { 0 };
ADS8688_Device_t adc_u7 = { 0 };

static const char * const u6_sensor_names[U6_SENSOR_COUNT] = {
    "VBAT_EXT",
    "MAP_EXT",
    "MAF_EXT",
    "FUEL_PRESS",
    "OIL_PRESS",
    "TPS1",
    "TPS2",
    "APP1"
};

static const char * const u7_sensor_names[U7_SENSOR_COUNT] = {
    "AUX1",
    "AUX2",
    "AUX3",
    "AUX4",
    "AUX5",
    "APP2",
    "CJ125_UA",
    "CJ125_UR"
};

static inline void ADS8688_Select(const ADS8688_Device_t *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
}

static inline void ADS8688_Deselect(const ADS8688_Device_t *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

static HAL_StatusTypeDef ADS8688_Transfer(ADS8688_Device_t *dev,
                                          const uint8_t *tx,
                                          uint8_t *rx,
                                          uint16_t len) {
    HAL_StatusTypeDef status;

    if (dev == NULL || dev->hspi == NULL || dev->cs_port == NULL) {
        return HAL_ERROR;
    }

    ADS8688_Select(dev);
    status = HAL_SPI_TransmitReceive(dev->hspi, (uint8_t *)tx, rx, len,
                                     ADS8688_SPI_TIMEOUT_MS);
    ADS8688_Deselect(dev);

    if (status != HAL_OK) {
        dev->error_count++;
    }

    return status;
}

static HAL_StatusTypeDef ADS8688_WriteReg(ADS8688_Device_t *dev,
                                          uint8_t reg,
                                          uint8_t val) {
    uint8_t tx[3] = {
        (uint8_t)(((reg & 0x7FU) << 1U) | 0x01U),
        val,
        0x00U
    };
    uint8_t rx[3] = { 0U };

    return ADS8688_Transfer(dev, tx, rx, 3U);
}

static HAL_StatusTypeDef ADS8688_ReadReg(ADS8688_Device_t *dev,
                                         uint8_t reg,
                                         uint8_t *val) {
    uint8_t tx[3] = {
        (uint8_t)((reg & 0x7FU) << 1U),
        0x00U,
        0x00U
    };
    uint8_t rx[3] = { 0U };
    HAL_StatusTypeDef status;

    if (val == NULL) {
        return HAL_ERROR;
    }

    status = ADS8688_Transfer(dev, tx, rx, 3U);
    if (status == HAL_OK) {
        *val = rx[2];
    }

    return status;
}

static HAL_StatusTypeDef ADS8688_SendCommand(ADS8688_Device_t *dev,
                                             uint8_t cmd_msb,
                                             uint16_t *raw_out) {
    uint8_t tx[4] = { cmd_msb, 0x00U, 0x00U, 0x00U };
    uint8_t rx[4] = { 0U };
    HAL_StatusTypeDef status;

    status = ADS8688_Transfer(dev, tx, rx, 4U);
    if (status == HAL_OK && raw_out != NULL) {
        *raw_out = (uint16_t)(((uint16_t)rx[2] << 8U) | (uint16_t)rx[3]);
    }

    return status;
}

static HAL_StatusTypeDef ADS8688_ReadSingleChannel(ADS8688_Device_t *dev,
                                                   uint8_t channel,
                                                   float *voltage) {
    HAL_StatusTypeDef status;
    uint16_t raw = 0U;
    float volts;

    if (dev == NULL || !dev->initialized || channel >= ADS8688_NUM_CHANNELS) {
        return HAL_ERROR;
    }

    /* Frame 1: seleciona e amostra o canal desejado (pipeline de 1 frame) */
    status = ADS8688_SendCommand(dev, ADS8688_CMD_MAN_CH(channel), NULL);
    if (status != HAL_OK) {
        return status;
    }

    /* Frame 2: envia NO_OP para extrair os 16 bits da conversao em SDO */
    status = ADS8688_SendCommand(dev, ADS8688_CMD_NO_OP, &raw);
    if (status != HAL_OK) {
        return status;
    }

    volts = ADS8688_RawToVoltage(raw, dev->range[channel]);
    dev->raw_values[channel] = raw;
    dev->voltages[channel] = volts;

    if (voltage != NULL) {
        *voltage = volts;
    }

    return HAL_OK;
}

static HAL_StatusTypeDef ADS8688_ReadAllChannelsDevice(ADS8688_Device_t *dev) {
    HAL_StatusTypeDef status;
    uint8_t ch;

    if (dev == NULL || !dev->initialized) {
        return HAL_ERROR;
    }

    /* Frame 0: AUTO_RST reinicia o sequenciador para CH0 e inicia amostragem */
    status = ADS8688_SendCommand(dev, ADS8688_CMD_AUTO_RST, NULL);
    if (status != HAL_OK) {
        return status;
    }

    /* Frames 1..8: cada NO_OP le CH[ch] e dispara a amostragem de CH[ch+1] */
    for (ch = 0U; ch < ADS8688_NUM_CHANNELS; ch++) {
        uint16_t raw = 0U;

        status = ADS8688_SendCommand(dev, ADS8688_CMD_NO_OP, &raw);
        if (status != HAL_OK) {
            return status;
        }

        dev->raw_values[ch] = raw;
        dev->voltages[ch] = ADS8688_RawToVoltage(raw, dev->range[ch]);
    }

    return HAL_OK;
}

HAL_StatusTypeDef ADS8688_InitDevice(ADS8688_Device_t *dev,
                                     SPI_HandleTypeDef *hspi,
                                     GPIO_TypeDef *cs_port,
                                     uint16_t cs_pin) {
    uint8_t verify_seq = 0U;
    uint8_t verify_range = 0U;
    uint8_t ch;

    if (dev == NULL || hspi == NULL || cs_port == NULL) {
        return HAL_ERROR;
    }

    memset(dev, 0, sizeof(*dev));
    dev->hspi = hspi;
    dev->cs_port = cs_port;
    dev->cs_pin = cs_pin;
    ADS8688_Deselect(dev);

    for (ch = 0U; ch < ADS8688_NUM_CHANNELS; ch++) {
        dev->range[ch] = ADS8688_RANGE_UNIPOLAR_1_25_VREF;
    }

    /* Reset por software antes de configurar os registradores */
    if (ADS8688_SendCommand(dev, ADS8688_CMD_RST, NULL) != HAL_OK) {
        return HAL_ERROR;
    }
    HAL_Delay(1U);

    /* Liga todos os 8 canais e habilita os 8 canais na varredura AUTO_RST */
    if (ADS8688_WriteReg(dev, ADS8688_REG_CH_PWR_DN, 0x00U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (ADS8688_WriteReg(dev, ADS8688_REG_AUTO_SEQ_EN, 0xFFU) != HAL_OK) {
        return HAL_ERROR;
    }
    if (ADS8688_WriteReg(dev, ADS8688_REG_FEATURE_SEL, 0x00U) != HAL_OK) {
        return HAL_ERROR;
    }

    /* Configura faixa unipolar 0..5.12 V (1.25 * VREF) em CH0..CH7 */
    for (ch = 0U; ch < ADS8688_NUM_CHANNELS; ch++) {
        if (ADS8688_WriteReg(dev, ADS8688_REG_RANGE_CH(ch), dev->range[ch]) != HAL_OK) {
            return HAL_ERROR;
        }
    }

    /* Leitura de confirmacao para validar comunicacao SPI e ~RST/~PD ativo */
    if (ADS8688_ReadReg(dev, ADS8688_REG_AUTO_SEQ_EN, &verify_seq) != HAL_OK ||
        ADS8688_ReadReg(dev, ADS8688_REG_RANGE_CH(0U), &verify_range) != HAL_OK) {
        return HAL_ERROR;
    }

    if (verify_seq != 0xFFU || verify_range != dev->range[0]) {
        dev->error_count++;
        return HAL_ERROR;
    }

    dev->initialized = true;
    return HAL_OK;
}

HAL_StatusTypeDef AnalogSensors_Init(SPI_HandleTypeDef *hspi) {
    HAL_StatusTypeDef st_u6;
    HAL_StatusTypeDef st_u7;

    if (hspi == NULL) {
        return HAL_ERROR;
    }

    /* Garante ambos os CS em nivel alto antes de acessar o barramento SPI1 */
    HAL_GPIO_WritePin(ADS8688_U6_CS_PORT, ADS8688_U6_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ADS8688_U7_CS_PORT, ADS8688_U7_CS_PIN, GPIO_PIN_SET);

    st_u6 = ADS8688_InitDevice(&adc_u6, hspi, ADS8688_U6_CS_PORT, ADS8688_U6_CS_PIN);
    st_u7 = ADS8688_InitDevice(&adc_u7, hspi, ADS8688_U7_CS_PORT, ADS8688_U7_CS_PIN);

    return (st_u6 == HAL_OK && st_u7 == HAL_OK) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef AnalogSensors_SetChannelRange(ADS8688_Device_t *dev,
                                                uint8_t channel,
                                                uint8_t range) {
    uint8_t verify_range = 0U;

    if (dev == NULL || !dev->initialized || channel >= ADS8688_NUM_CHANNELS) {
        return HAL_ERROR;
    }

    if (ADS8688_WriteReg(dev, ADS8688_REG_RANGE_CH(channel), range) != HAL_OK) {
        return HAL_ERROR;
    }
    if (ADS8688_ReadReg(dev, ADS8688_REG_RANGE_CH(channel), &verify_range) != HAL_OK ||
        verify_range != range) {
        dev->error_count++;
        return HAL_ERROR;
    }

    dev->range[channel] = range;
    return HAL_OK;
}

HAL_StatusTypeDef AnalogSensors_U6_ReadSensor(SensorU6_t sensor, float *voltage) {
    if (sensor >= U6_SENSOR_COUNT) {
        return HAL_ERROR;
    }
    return ADS8688_ReadSingleChannel(&adc_u6, (uint8_t)sensor, voltage);
}

HAL_StatusTypeDef AnalogSensors_U7_ReadSensor(SensorU7_t sensor, float *voltage) {
    if (sensor >= U7_SENSOR_COUNT) {
        return HAL_ERROR;
    }
    return ADS8688_ReadSingleChannel(&adc_u7, (uint8_t)sensor, voltage);
}

HAL_StatusTypeDef AnalogSensors_U6_ReadAllChannels(void) {
    return ADS8688_ReadAllChannelsDevice(&adc_u6);
}

HAL_StatusTypeDef AnalogSensors_U7_ReadAllChannels(void) {
    return ADS8688_ReadAllChannelsDevice(&adc_u7);
}

HAL_StatusTypeDef AnalogSensors_ReadAll(void) {
    HAL_StatusTypeDef st_u6 = AnalogSensors_U6_ReadAllChannels();
    HAL_StatusTypeDef st_u7 = AnalogSensors_U7_ReadAllChannels();

    return (st_u6 == HAL_OK && st_u7 == HAL_OK) ? HAL_OK : HAL_ERROR;
}

float AnalogSensors_GetRatio(float sensor_voltage) {
    float vsens = VSENS_GetVoltage();

    if (vsens <= 0.1f) {
        vsens = MAP_SUPPLY_NOMINAL;
    }

    return sensor_voltage / vsens;
}

float AnalogSensors_U6_GetRatio(SensorU6_t sensor) {
    if (sensor >= U6_SENSOR_COUNT) {
        return 0.0f;
    }
    return AnalogSensors_GetRatio(adc_u6.voltages[sensor]);
}

float AnalogSensors_U7_GetRatio(SensorU7_t sensor) {
    if (sensor >= U7_SENSOR_COUNT) {
        return 0.0f;
    }
    return AnalogSensors_GetRatio(adc_u7.voltages[sensor]);
}

float AnalogSensors_GetBatteryVoltage(void) {
    return adc_u6.voltages[U6_VBAT_EXT] * VBAT_EXT_DIVIDER_GAIN;
}

const char *AnalogSensors_U6_GetSensorName(SensorU6_t sensor) {
    if (sensor >= U6_SENSOR_COUNT) {
        return "UNKNOWN";
    }
    return u6_sensor_names[sensor];
}

const char *AnalogSensors_U7_GetSensorName(SensorU7_t sensor) {
    if (sensor >= U7_SENSOR_COUNT) {
        return "UNKNOWN";
    }
    return u7_sensor_names[sensor];
}
