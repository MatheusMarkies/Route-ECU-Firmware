/*
 * MAX9924_driver.h
 *
 *  Created on: 27 de jan. de 2026
 *      Author: Matheus Markies
 */

#ifndef INC_CRANKANDCAM_DRIVER
#define INC_CRANKANDCAM_DRIVER

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

//Resolucao dos Input Captures usando o pre escaler de 124 e HCLK de 125MHz: CK_CNT = HCLK / (PSC+1) = 1000000 Hz ~ 0.001ms
#define LARGEST_RATIO 2

#define DEBUG_CKP 1

typedef enum {
    SENSOR_CKP = 0,
    SENSOR_CMP = 1
} VR_Sensor_Type_t;

// Estado da leitura
typedef enum {
    VR_STATE_LOW = 0,   // Sinal em nível baixo
    VR_STATE_HIGH = 1   // Sinal em nível alto dente detectado
} VR_State_t;

// Evento detectado
typedef enum {
    VR_EVENT_NONE = 0,      // Nenhum evento
    VR_EVENT_RISING = 1,    // Borda de subida (início do dente)
    VR_EVENT_FALLING = 2    // Borda de descida (fim do dente)
} VR_Event_t;

typedef struct {
    // Configuração
    GPIO_TypeDef *gpio_port;        // Porta GPIO do pino COUT
    uint16_t gpio_pin;              // Pino GPIO do COUT
    VR_Sensor_Type_t type;          // Tipo do sensor

    uint8_t sensor_is_vr = 0;

    // Contadores
    uint32_t pulse_count;           // Contador total de pulsos
    uint32_t pulse_count_per_rev;   // Pulsos por revolução (configurável)
    uint32_t revolution_count;      // Contador de revoluções
    uint8_t is_first_rev;

    // Timing
    uint32_t last_edge_time;        // Timestamp da última borda (ms)
    uint32_t current_edge_time;        // Timestamp da última borda (ms)
    float elapsed_time;                // Período de uma rotação (us)
    float last_period;
    float period;

    // RPM e velocidade
    float rpm;                      // Rotações por minuto calculadas
    float frequency_hz;             // Frequência em Hz
    uint32_t filtered_delta_us;

    uint16_t tooths;

    uint32_t timeout_ms;            // Timeout para considerar sinal inválido
    bool isSync;

} VR_Sensor_t;

extern VR_Sensor_t ckp_sensor;  // Sensor de virabrequim (CKP)
extern VR_Sensor_t cmp_sensor;  // Sensor de comando (CMP)
extern TIM_HandleTypeDef htim2;

#define CKP_CMP_TIM_HANDLE      (&htim2)
#define CKP_CMP_TIM_INSTANCE    TIM2

#define CKP_CHANNEL 			TIM_CHANNEL_3
#define CMP_CHANNEL 			TIM_CHANNEL_4

#define CKP_ACTIVE_CHANNEL 		HAL_TIM_ACTIVE_CHANNEL_3
#define CMP_ACTIVE_CHANNEL 		HAL_TIM_ACTIVE_CHANNEL_4

HAL_StatusTypeDef VR_Init(uint32_t ckp_pulses_per_rev, uint32_t ckp_tooths, uint32_t cmp_pulses_per_rev, uint32_t cmp_tooths, uint32_t timeout_ms);

/**
 * @brief Executa a detecção de pulsos do CKP ou CMP
 * @param type Tipo do sensor
 */
void VR_InputCaptureCallback(VR_Sensor_Type_t type);

/**
 * @brief Retorna nome do sensor como string
 * @param type Tipo do sensor
 * @return String com nome do sensor
 */
const char* VR_GetSensorName(VR_Sensor_Type_t type);

#endif /* INC_CRANKANDCAM_DRIVER */
