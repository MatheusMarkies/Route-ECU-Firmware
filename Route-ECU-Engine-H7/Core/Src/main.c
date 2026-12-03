/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fatfs.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "cJSON.h"
#include "communication_serial_protocol.h"
#include "analog_sensors_driver.h"
#include "crank_and_cam_driver.h"
#include "lambda_wideband_controller.h"
#include "engine_control.h"
#include "Internal_MAP_sensor.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define __HAL_TIM_SET_OC_MODE(__HANDLE__, __CHANNEL__, __MODE__) \
do { \
    if ((__CHANNEL__) == TIM_CHANNEL_1) { \
        MODIFY_REG((__HANDLE__)->Instance->CCMR1, TIM_CCMR1_OC1M, (__MODE__)); \
    } else if ((__CHANNEL__) == TIM_CHANNEL_2) { \
        MODIFY_REG((__HANDLE__)->Instance->CCMR1, TIM_CCMR1_OC2M, ((__MODE__) << 8U)); \
    } else if ((__CHANNEL__) == TIM_CHANNEL_3) { \
        MODIFY_REG((__HANDLE__)->Instance->CCMR2, TIM_CCMR2_OC3M, (__MODE__)); \
    } else if ((__CHANNEL__) == TIM_CHANNEL_4) { \
        MODIFY_REG((__HANDLE__)->Instance->CCMR2, TIM_CCMR2_OC4M, ((__MODE__) << 8U)); \
    } \
} while(0)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

RTC_HandleTypeDef hrtc;

SD_HandleTypeDef hsd1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
SPI_HandleTypeDef hspi4;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim16;
TIM_HandleTypeDef htim17;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC1_Init(void);
static void MX_RTC_Init(void);
static void MX_SDMMC1_SD_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_SPI4_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM16_Init(void);
static void MX_TIM17_Init(void);
static void MX_TIM8_Init(void);
/* USER CODE BEGIN PFP */
void I2C_Scanner(I2C_HandleTypeDef *hi2c);
void SEND_VR_CallBack(Command_Result_t result, char *answer);
void SEND_ADC_CallBack(Command_Result_t result, char *answer);
void SEND_Battery_CallBack(Command_Result_t result, char *answer);
void SEND_Engine_CallBack(Command_Result_t result, char *answer);
void ADC_Read_Cycle(void);

void ENGINE_INJECTOR_SCHEDULE_TEST_TOGGLE(void);
void ENGINE_IGNITION_SCHEDULE_TEST_TOGGLE(void);

void TIM1_Init_Config(void);
void TIM4_Init_Config(void);
void TIM5_Init_Config(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint32_t captureValue = 0;
uint32_t previousCaptureValue = 0;
uint32_t frequency = 0;

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM5 && htim->Channel == CKP_ACTIVE_CHANNEL) {
		VR_InputCaptureCallback(SENSOR_CKP);
	}
	if (htim->Instance == TIM5 && htim->Channel == CMP_ACTIVE_CHANNEL) {
		VR_InputCaptureCallback(SENSOR_CMP);
	}
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM5 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {

	}

	if (htim->Instance == TIM5 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4) {
		ENGINE_PhaseOCCallback();
	}

	if (htim->Instance == TIM1) {
		ENGINE_Injector_OutputCompareCallback(htim);
	}

	if (htim->Instance == TIM4) {
		ENGINE_Ignition_OutputCompareCallback(htim);
	}
}

void I2C_Scanner(I2C_HandleTypeDef *hi2c) {
	char smallBuf[16];
	uint8_t devices_found = 0;

	printf("\r\n--- Scanning I2C bus ---\r\n");

	for (uint8_t addr = 1; addr < 128; addr++) {
		if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t) (addr << 1), 2, 10)
				== HAL_OK) {

			snprintf(smallBuf, sizeof(smallBuf), "0x%02X", addr);
			printf("Device found at: %s (8-bit: 0x%02X)\r\n", smallBuf,
					addr << 1);

			devices_found++;
		}
	}

	if (devices_found == 0) {
		printf("No I2C devices found!\r\n");
	} else {
		printf("\r\nTotal devices found: %u\r\n", devices_found);
	}

	printf("--- Scan Complete ---\r\n");
}

static char* ADC_GenerateJSON(void) {
	cJSON *root = cJSON_CreateObject();
	char str_buffer[32];

	if (root == NULL) {
		return NULL;
	}

	// --- ADC U16 ---
	cJSON *adc_u16_array = cJSON_CreateArray();
	for (int i = 0; i < 8; i++) {
		cJSON *sensor = cJSON_CreateObject();
		cJSON_AddStringToObject(sensor, "sensor", AD7998_U16_GetSensorName(i));

		cJSON_AddNumberToObject(sensor, "raw", adc_u16.raw_values[i]);

		snprintf(str_buffer, sizeof(str_buffer), "%.4f", adc_u16.voltages[i]);
		cJSON_AddRawToObject(sensor, "voltage", str_buffer);

		cJSON_AddItemToArray(adc_u16_array, sensor);
	}
	cJSON_AddItemToObject(root, "adc_u16", adc_u16_array);

	// --- ADC U17 ---
	cJSON *adc_u17_array = cJSON_CreateArray();
	for (int i = 0; i < 8; i++) {
		cJSON *sensor = cJSON_CreateObject();
		cJSON_AddStringToObject(sensor, "sensor", AD7998_U17_GetSensorName(i));

		cJSON_AddNumberToObject(sensor, "raw", adc_u17.raw_values[i]);

		snprintf(str_buffer, sizeof(str_buffer), "%.4f", adc_u17.voltages[i]);
		cJSON_AddRawToObject(sensor, "voltage", str_buffer);

		cJSON_AddItemToArray(adc_u17_array, sensor);
	}
	cJSON_AddItemToObject(root, "adc_u17", adc_u17_array);

	char *json_string = cJSON_PrintUnformatted(root);

	if (json_string != NULL) {
		size_t total_len = strlen(json_string) + 1;
		char *final_string = (char*) malloc(total_len);
		if (final_string != NULL) {
			snprintf(final_string, total_len, "%s", json_string);
		}
		cJSON_free(json_string);
		cJSON_Delete(root);
		return final_string;
	}

	cJSON_Delete(root);
	return NULL;
}

static char* VR_GenerateJSON(void) {
	cJSON *root = cJSON_CreateObject();
	char str_buffer[32];

	if (root == NULL) {
		return NULL;
	}

	cJSON *ckp = cJSON_CreateObject();
	cJSON *cmp = cJSON_CreateObject();
	if (ckp == NULL || cmp == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	// --- CKP Data ---
	snprintf(str_buffer, sizeof(str_buffer), "%.4f", ckp_sensor.rpm);
	cJSON_AddRawToObject(ckp, "rpm", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.4f", ckp_sensor.frequency_hz);
	cJSON_AddRawToObject(ckp, "frequence", str_buffer);

	cJSON_AddNumberToObject(ckp, "pulses", ckp_sensor.pulse_count);
	cJSON_AddNumberToObject(ckp, "revolutions", ckp_sensor.revolution_count);

	cJSON_AddNumberToObject(ckp, "period", ckp_sensor.period);

	// --- CMP Data ---
	snprintf(str_buffer, sizeof(str_buffer), "%.4f", cmp_sensor.rpm);
	cJSON_AddRawToObject(cmp, "rpm", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.4f", cmp_sensor.frequency_hz);
	cJSON_AddRawToObject(cmp, "frequence", str_buffer);

	cJSON_AddNumberToObject(cmp, "pulses", cmp_sensor.pulse_count);
	cJSON_AddNumberToObject(cmp, "revolutions", cmp_sensor.revolution_count);

	cJSON_AddNumberToObject(ckp, "period", cmp_sensor.period);

	cJSON_AddItemToObject(root, "ckp", ckp);
	cJSON_AddItemToObject(root, "cmp", cmp);

	char *json_string = cJSON_PrintUnformatted(root);

	if (json_string != NULL) {
		size_t total_len = strlen(json_string) + 1;
		char *final_string = (char*) malloc(total_len);
		if (final_string != NULL) {
			snprintf(final_string, total_len, "%s", json_string);
		}
		cJSON_free(json_string);
		cJSON_Delete(root);
		return final_string;
	}

	cJSON_Delete(root);
	return NULL;
}

static char* BATTERY_GenerateJSON(void) {
	char str_buffer[32];

	cJSON *root = cJSON_CreateObject();
	if (root == NULL) {
		return NULL;
	}

	cJSON *battery_object = cJSON_CreateObject();
	if (battery_object == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	snprintf(str_buffer, sizeof(str_buffer), "%.4f", battery.voltage);
	cJSON_AddRawToObject(battery_object, "voltage", str_buffer);

	cJSON_AddNumberToObject(battery_object, "raw_adc", battery.raw_adc);

	snprintf(str_buffer, sizeof(str_buffer), "%.4f", battery.linear_cte);
	cJSON_AddRawToObject(battery_object, "linear_cte", str_buffer);

	cJSON *lvL_object = cJSON_CreateObject();
	if (lvL_object == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	snprintf(str_buffer, sizeof(str_buffer), "%.4f",
			(float) battery.lvL.voltage);
	cJSON_AddRawToObject(lvL_object, "voltage", str_buffer);

	cJSON_AddNumberToObject(lvL_object, "raw_adc", battery.lvL.raw_adc);

	cJSON_AddItemToObject(battery_object, "lvL", lvL_object);

	cJSON *lvH_object = cJSON_CreateObject();
	if (lvH_object == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	snprintf(str_buffer, sizeof(str_buffer), "%.4f",
			(float) battery.lvH.voltage);
	cJSON_AddRawToObject(lvH_object, "voltage", str_buffer);

	cJSON_AddNumberToObject(lvH_object, "raw_adc", battery.lvH.raw_adc);

	cJSON_AddItemToObject(battery_object, "lvH", lvH_object);

	cJSON_AddItemToObject(root, "battery", battery_object);

	char *json_string = cJSON_PrintUnformatted(root);

	if (json_string != NULL) {
		size_t total_len = strlen(json_string) + 1;
		char *final_string = (char*) malloc(total_len);
		if (final_string != NULL) {
			snprintf(final_string, total_len, "%s", json_string);
		}
		cJSON_free(json_string);
		cJSON_Delete(root);
		return final_string;
	}

	cJSON_Delete(root);
	return NULL;
}

static char* ENGINE_GenerateJSON(void) {
	char str_buffer[32];

	cJSON *root = cJSON_CreateObject();
	if (root == NULL) {
		return NULL;
	}

	cJSON *engine_object = cJSON_CreateObject();
	if (engine_object == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	cJSON *crankshaft = cJSON_CreateObject();
	cJSON *camshaft = cJSON_CreateObject();
	if (crankshaft == NULL || camshaft == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	snprintf(str_buffer, sizeof(str_buffer), "%.4f",
			(float) engine.crankshaft_angular_velocity);
	cJSON_AddRawToObject(crankshaft, "angularvelocity", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.4f",
			(float) engine.crankshaft_angular_acc);
	cJSON_AddRawToObject(crankshaft, "angularacc", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.6f",
			(float) engine.crankshaft_angle);
	cJSON_AddRawToObject(crankshaft, "angle", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.4f",
			(float) engine.camshaft_angular_velocity);
	cJSON_AddRawToObject(camshaft, "angularvelocity", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.4f",
			(float) engine.camshaft_angular_acc);
	cJSON_AddRawToObject(camshaft, "angularacc", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.6f",
			(float) engine.camshaft_angle);
	cJSON_AddRawToObject(camshaft, "angle", str_buffer);

	cJSON_AddItemToObject(engine_object, "crankshaft", crankshaft);
	cJSON_AddItemToObject(engine_object, "camshaft", camshaft);

	cJSON_AddStringToObject(engine_object, "piston_one",
			ENGINE_GetPhaseName(engine.cyl_status[0].current_phase));
	cJSON_AddStringToObject(engine_object, "piston_two",
			ENGINE_GetPhaseName(engine.cyl_status[1].current_phase));
	cJSON_AddStringToObject(engine_object, "piston_three",
			ENGINE_GetPhaseName(engine.cyl_status[2].current_phase));
	cJSON_AddStringToObject(engine_object, "piston_four",
			ENGINE_GetPhaseName(engine.cyl_status[3].current_phase));

	cJSON_AddItemToObject(root, "engine", engine_object);

	char *json_string = cJSON_PrintUnformatted(root);

	if (json_string != NULL) {
		size_t total_len = strlen(json_string) + 1;
		char *final_string = (char*) malloc(total_len);
		if (final_string != NULL) {
			snprintf(final_string, total_len, "%s", json_string);
		}
		cJSON_free(json_string);
		cJSON_Delete(root);
		return final_string;
	}

	cJSON_Delete(root);
	return NULL;
}
static const char* CYL_KEYS[] = {"cyl_0", "cyl_1", "cyl_2", "cyl_3"};
static char* CYCLE_GenerateJSON(void) {
	char str_buffer[32];

	cJSON *root = cJSON_CreateObject();
	if (root == NULL) {
		return NULL;
	}

	cJSON *cycle_object = cJSON_CreateObject();
	if (cycle_object == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	cJSON *crankshaft = cJSON_CreateObject();
	cJSON *camshaft = cJSON_CreateObject();
	if (crankshaft == NULL || camshaft == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	for (int i = 0; i < 4; i++) {
		cJSON *cyl = cJSON_CreateObject();
		snprintf(str_buffer, sizeof(str_buffer), "%.4f",
				telemetry.cyl_telemetry[i].dwell_angle);
		cJSON_AddRawToObject(cyl, "dwell_angle", str_buffer);

		snprintf(str_buffer, sizeof(str_buffer), "%.4f",
				telemetry.cyl_telemetry[i].spark_angle);
		cJSON_AddRawToObject(cyl, "spark_angle", str_buffer);

		cJSON_AddItemToObject(cycle_object, CYL_KEYS[i], cyl);
	}

	cJSON_AddItemToObject(root, "cycle", cycle_object);

	char *json_string = cJSON_PrintUnformatted(root);

	if (json_string != NULL) {
		size_t total_len = strlen(json_string) + 1;
		char *final_string = (char*) malloc(total_len);
		if (final_string != NULL) {
			snprintf(final_string, total_len, "%s", json_string);
		}
		cJSON_free(json_string);
		cJSON_Delete(root);
		return final_string;
	}

	cJSON_Delete(root);
	return NULL;
}

static char* MAP_GenerateJSON(void) {
	char str_buffer[32];

	cJSON *root = cJSON_CreateObject();
	if (root == NULL) {
		return NULL;
	}

	cJSON *map_object = cJSON_CreateObject();
	if (map_object == NULL) {
		cJSON_Delete(root);
		return NULL;
	}

	// --- Variáveis de Pressão e ADC ---
	snprintf(str_buffer, sizeof(str_buffer), "%.4f", map.pressure);
	cJSON_AddRawToObject(map_object, "pressure", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.4f", map.pressure_cycle);
	cJSON_AddRawToObject(map_object, "pressure_cycle", str_buffer);

	snprintf(str_buffer, sizeof(str_buffer), "%.4f", map.baro);
	cJSON_AddRawToObject(map_object, "baro", str_buffer);

	cJSON_AddNumberToObject(map_object, "raw_adc", map.raw_adc);

	snprintf(str_buffer, sizeof(str_buffer), "%.6f", map.linear_cte);
	cJSON_AddRawToObject(map_object, "linear_cte", str_buffer);

	// --- Calibração Baixa (calL) ---
	cJSON *calL_object = cJSON_CreateObject();
	if (calL_object == NULL) {
		cJSON_Delete(root);
		return NULL;
	}
	snprintf(str_buffer, sizeof(str_buffer), "%.4f", map.calL.pressure);
	cJSON_AddRawToObject(calL_object, "pressure", str_buffer);
	cJSON_AddNumberToObject(calL_object, "raw_adc", map.calL.raw_adc);
	cJSON_AddItemToObject(map_object, "calL", calL_object);

	// --- Calibração Alta (calH) ---
	cJSON *calH_object = cJSON_CreateObject();
	if (calH_object == NULL) {
		cJSON_Delete(root);
		return NULL;
	}
	snprintf(str_buffer, sizeof(str_buffer), "%.4f", map.calH.pressure);
	cJSON_AddRawToObject(calH_object, "pressure", str_buffer);
	cJSON_AddNumberToObject(calH_object, "raw_adc", map.calH.raw_adc);
	cJSON_AddItemToObject(map_object, "calH", calH_object);

	// --- Status e Diagnóstico ---
	cJSON_AddBoolToObject(map_object, "valid", map.valid);
	cJSON_AddNumberToObject(map_object, "fault_count", map.fault_count);

	cJSON_AddItemToObject(root, "map", map_object);

	char *json_string = cJSON_PrintUnformatted(root);

	if (json_string != NULL) {
		size_t total_len = strlen(json_string) + 1;
		char *final_string = (char*) malloc(total_len);
		if (final_string != NULL) {
			snprintf(final_string, total_len, "%s", json_string);
		}
		cJSON_free(json_string);
		cJSON_Delete(root);
		return final_string;
	}

	cJSON_Delete(root);
	return NULL;
}

void SEND_VR_CallBack(Command_Result_t result, char *answer) {
	if (result == CMD_RESULT_SUCCESS) {
		SERIAL_SendJSON(VR_GenerateJSON(), "OK", 150,
		NULL);
	} else if (result == CMD_RESULT_TIMEOUT) {

	}
}

void SEND_ADC_CallBack(Command_Result_t result, char *answer) {
	if (result == CMD_RESULT_SUCCESS) {
		SERIAL_SendJSON(ADC_GenerateJSON(), "OK", 150,
		NULL);
	} else if (result == CMD_RESULT_TIMEOUT) {

	}
}

void SEND_Battery_CallBack(Command_Result_t result, char *answer) {
	if (result == CMD_RESULT_SUCCESS) {
		SERIAL_SendJSON(BATTERY_GenerateJSON(), "OK", 150,
		NULL);
	} else if (result == CMD_RESULT_TIMEOUT) {

	}
}

void SEND_Engine_CallBack(Command_Result_t result, char *answer) {
	if (result == CMD_RESULT_SUCCESS) {
		SERIAL_SendJSON(ENGINE_GenerateJSON(), "OK", 150,
		NULL);
	} else if (result == CMD_RESULT_TIMEOUT) {

	}
}

void SEND_Telemetry_CallBack(Command_Result_t result, char *answer) {
	if (result == CMD_RESULT_SUCCESS) {
		SERIAL_SendJSON(CYCLE_GenerateJSON(), "OK", 150,
		NULL);
	} else if (result == CMD_RESULT_TIMEOUT) {

	}
}

void ADC_Read_Cycle(void) {
	if (AD7998_U16_ReadAllChannels() != HAL_OK) {
		printf("Erro ao ler ADC U16\r\n");
		return;
	}

	if (AD7998_U17_ReadAllChannels() != HAL_OK) {
		printf("Erro ao ler ADC U17\r\n");
		return;
	}
}

void ENGINE_INJECTOR_SCHEDULE_TEST_TOGGLE(void) {
	injector_schedule_test = !injector_schedule_test;
}

void ENGINE_IGNITION_SCHEDULE_TEST_TOGGLE(void) {
	ignition_schedule_test = !ignition_schedule_test;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART3_UART_Init();
  MX_I2C1_Init();
  MX_TIM5_Init();
  MX_TIM4_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_USB_DEVICE_Init();
  MX_RTC_Init();
  MX_SDMMC1_SD_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_SPI4_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM16_Init();
  MX_TIM17_Init();
  MX_FATFS_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
	SERIAL_Init();

	printf("hi2c1:\r\n");
	I2C_Scanner(&hi2c1);
	printf("hi2c2:\r\n");
	I2C_Scanner(&hi2c2);

	TIM1_Init_Config();
	TIM4_Init_Config();
	TIM5_Init_Config();

	HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);

	//Protocolo de Software Desktop

	//Inicializacão dos ADCs
	if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED)
			!= HAL_OK) {
		Error_Handler();
	}

	BATTERY_Init();
	BATTERY_LoadDefaultCurve();

	MAP_Init();
	MAP_LoadDefaultCurve();

	VSENS_RequestAsync();

	HAL_Delay(50);

	if (MAP_Update() && map.pressure > 80.0f) {
	    map.baro = map.pressure;
	    map.pressure_cycle = map.baro;
	    printf("[MAP] Baro na chave: %.1f kPa\r\n", map.baro);
	} else {
	    printf("[MAP] AVISO: baro nao capturada, mantendo %.1f kPa\r\n", map.baro);
	}

	if (AnalogSensors_Init(&hspi1) != HAL_OK) {
	}

	if (VR_Init(58, 60, 3, 4, 1000) == HAL_OK) {
		printf("VR sensors successfully initialized!\r\n");
	} else
		printf("Error starting VR sensors!\r\n");

	VSENS_Update();

	printf("\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
		/*static uint32_t last_ADC_read = 0;
		if (HAL_GetTick() - last_ADC_read >= 5) {
			last_ADC_read = HAL_GetTick();
			ADC_Read_Cycle();
		}

		static uint32_t last_BATTERY_read = 0;
		if (HAL_GetTick() - last_BATTERY_read >= 15) {
			last_BATTERY_read = HAL_GetTick();
			BATTERY_Poll();
		}

		SERIAL_ProcessQueue();
		SERIAL_CheckRXCommand();

		ENGINE_Injector_TestLoop();
		ENGINE_Ignition_TestLoop();

		ENGINE_Injector_ScheduleTestLoop();
		ENGINE_Ignition_ScheduleTestLoop();

		ENGINE_IGNITION_SCHEDULE_TEST_TOGGLE();

		static uint32_t last_telemetry_tick = 0;
		if ((HAL_GetTick() - last_telemetry_tick) >= 75) {
			last_telemetry_tick = HAL_GetTick();

			//if (is_connected) {

				static uint8_t telemetry_step = 0;

				if (!SERIAL_IsQueueFull() && current_command.active == 0) {

					last_telemetry_tick = HAL_GetTick();

					switch (telemetry_step) {
					case 0:
					    //SERIAL_SendCommand("AT+VR", NULL, 0, NULL);
					    SERIAL_SendJSON(VR_GenerateJSON(), NULL, 0, NULL);
					    telemetry_step++;
					    break;

					case 1:
					    //SERIAL_SendCommand("AT+ADC", NULL, 0, NULL);
					    SERIAL_SendJSON(ADC_GenerateJSON(), NULL, 0, NULL);
					    telemetry_step++;
					    break;

					case 2:
					    //SERIAL_SendCommand("AT+BATTERY", NULL, 0, NULL);
					    SERIAL_SendJSON(BATTERY_GenerateJSON(), NULL, 0, NULL);
					    telemetry_step++;
					    break;

					case 3:
					    //SERIAL_SendCommand("AT+TELEMETRY", NULL, 0, NULL);
					    SERIAL_SendJSON(CYCLE_GenerateJSON(), NULL, 0, NULL);
					    telemetry_step++;
					    break;

					case 4:
					    //SERIAL_SendCommand("AT+ENGINE", NULL, 0, NULL);
					    SERIAL_SendJSON(MAP_GenerateJSON(), NULL, 0, NULL);
					    telemetry_step++;
					    break;

					case 5:
					    //SERIAL_SendCommand("AT+ENGINE", NULL, 0, NULL);
					    SERIAL_SendJSON(ENGINE_GenerateJSON(), NULL, 0, NULL);
					    telemetry_step = 0;
					    break;
					}
				}*/
			/*} else {
#ifdef DEBUG_PROTOCOL
				printf("Try Connect to Workbench... \r\n");
#endif
				SERIAL_SendCommand("AT", "OK", 300, SERIAL_CheckConnection);
			}*/
		//}

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 120;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 20;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x307075B1;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief SDMMC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SDMMC1_SD_Init(void)
{

  /* USER CODE BEGIN SDMMC1_Init 0 */

  /* USER CODE END SDMMC1_Init 0 */

  /* USER CODE BEGIN SDMMC1_Init 1 */

  /* USER CODE END SDMMC1_Init 1 */
  hsd1.Instance = SDMMC1;
  hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
  hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
  hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_DISABLE;
  hsd1.Init.ClockDiv = 0;
  if (HAL_SD_Init(&hsd1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SDMMC1_Init 2 */

  /* USER CODE END SDMMC1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 0x0;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi2.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi2.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi2.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi2.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi2.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi2.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi2.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi2.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  hspi2.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief SPI4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI4_Init(void)
{

  /* USER CODE BEGIN SPI4_Init 0 */

  /* USER CODE END SPI4_Init 0 */

  /* USER CODE BEGIN SPI4_Init 1 */

  /* USER CODE END SPI4_Init 1 */
  /* SPI4 parameter configuration*/
  hspi4.Instance = SPI4;
  hspi4.Init.Mode = SPI_MODE_MASTER;
  hspi4.Init.Direction = SPI_DIRECTION_2LINES;
  hspi4.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi4.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi4.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi4.Init.NSS = SPI_NSS_SOFT;
  hspi4.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi4.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi4.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi4.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi4.Init.CRCPolynomial = 0x0;
  hspi4.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi4.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi4.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi4.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi4.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi4.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi4.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi4.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi4.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  hspi4.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI4_Init 2 */

  /* USER CODE END SPI4_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 239;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 239;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 0xFFFFFFFF;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 239;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 239;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 239;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 0xFFFFFFFF;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 11999;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief TIM16 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM16_Init(void)
{

  /* USER CODE BEGIN TIM16_Init 0 */

  /* USER CODE END TIM16_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM16_Init 1 */

  /* USER CODE END TIM16_Init 1 */
  htim16.Instance = TIM16;
  htim16.Init.Prescaler = 0;
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = 65535;
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim16.Init.RepetitionCounter = 0;
  htim16.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim16, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim16, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM16_Init 2 */

  /* USER CODE END TIM16_Init 2 */
  HAL_TIM_MspPostInit(&htim16);

}

/**
  * @brief TIM17 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM17_Init(void)
{

  /* USER CODE BEGIN TIM17_Init 0 */

  /* USER CODE END TIM17_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM17_Init 1 */

  /* USER CODE END TIM17_Init 1 */
  htim17.Instance = TIM17;
  htim17.Init.Prescaler = 239;
  htim17.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim17.Init.Period = 9999;
  htim17.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim17.Init.RepetitionCounter = 0;
  htim17.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim17, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim17, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM17_Init 2 */

  /* USER CODE END TIM17_Init 2 */
  HAL_TIM_MspPostInit(&htim17);

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MCU_COM_NSS_GPIO_Port, MCU_COM_NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, ADC1_CS_N_Pin|ADC2_CS_N_Pin|CJ125_RST_COM_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CKP_SRC_SEL_Pin|CMP_SRC_SEL_Pin|AUX_RESET_CMD_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CJ125_CS_MCU_N_GPIO_Port, CJ125_CS_MCU_N_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, ETC_PH_IN2_Pin|ETC_SLEEP_N_Pin|RELAY1_CMD_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : MCU_COM_NSS_Pin */
  GPIO_InitStruct.Pin = MCU_COM_NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MCU_COM_NSS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ADC1_CS_N_Pin ADC2_CS_N_Pin CJ125_RST_COM_Pin */
  GPIO_InitStruct.Pin = ADC1_CS_N_Pin|ADC2_CS_N_Pin|CJ125_RST_COM_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : CKP_SRC_SEL_Pin CMP_SRC_SEL_Pin CJ125_CS_MCU_N_Pin AUX_RESET_CMD_Pin */
  GPIO_InitStruct.Pin = CKP_SRC_SEL_Pin|CMP_SRC_SEL_Pin|CJ125_CS_MCU_N_Pin|AUX_RESET_CMD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : ETC_FAULT_N_Pin */
  GPIO_InitStruct.Pin = ETC_FAULT_N_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ETC_FAULT_N_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : IAC_STATUS_MCU_Pin IGN_SW_N_Pin */
  GPIO_InitStruct.Pin = IAC_STATUS_MCU_Pin|IGN_SW_N_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : MCU_COM_SYNC_IRQ_Pin */
  GPIO_InitStruct.Pin = MCU_COM_SYNC_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(MCU_COM_SYNC_IRQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ETC_PH_IN2_Pin ETC_SLEEP_N_Pin RELAY1_CMD_Pin */
  GPIO_InitStruct.Pin = ETC_PH_IN2_Pin|ETC_SLEEP_N_Pin|RELAY1_CMD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(ETC_FAULT_N_EXTI_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(ETC_FAULT_N_EXTI_IRQn);

  HAL_NVIC_SetPriority(MCU_COM_SYNC_IRQ_EXTI_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(MCU_COM_SYNC_IRQ_EXTI_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void TIM1_Init_Config(void) {
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);

	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_5,
			__HAL_TIM_GET_COUNTER(&htim1) + 10); //__HAL_TIM_GET_COUNTER(&htim1) + 10 a cada 10 ticks
	HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_5);

	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_6,
			__HAL_TIM_GET_COUNTER(&htim1) + 10); //__HAL_TIM_GET_COUNTER(&htim1) + 10 a cada 10 ticks
	HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_6);

	HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4);

	HAL_TIM_Base_Start(&htim1);
}

void TIM4_Init_Config(void) {
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);

	HAL_TIM_OC_Start(&htim4, TIM_CHANNEL_1);
	HAL_TIM_OC_Start(&htim4, TIM_CHANNEL_2);
	HAL_TIM_OC_Start(&htim4, TIM_CHANNEL_3);
	HAL_TIM_OC_Start(&htim4, TIM_CHANNEL_4);

	HAL_TIM_Base_Start(&htim4);
}

void TIM5_Init_Config(void) {
	HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_1);
	HAL_TIM_IC_Start_IT(&htim5, TIM_CHANNEL_2);

	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3,
	__HAL_TIM_GET_COUNTER(&htim5) + 10); //__HAL_TIM_GET_COUNTER(&htim5) + 10 a cada 10 ticks
	HAL_TIM_OC_Start_IT(&htim5, TIM_CHANNEL_3);

	HAL_TIM_OC_Start_IT(&htim5, TIM_CHANNEL_4);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART1) {
		//PROTOCOL_RX_Callback();
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART1) {
		//PROTOCOL_TX_Callback();
	}
}

int _write(int file, char *ptr, int len) {
	HAL_UART_Transmit(&huart3, (uint8_t*) ptr, len, 1000);
	return len;
}
/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
	}
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
