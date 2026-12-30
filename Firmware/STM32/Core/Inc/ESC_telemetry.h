#ifndef ESC_TELEMETRY_H_
#define ESC_TELEMETRY_H_

#include "main.h"
#include "dshot.h"

#include <stdint.h>
#include <stdbool.h>


#define ESC_TELEMETRY_FRAME_SIZE     10U
#define ESC_TELEMETRY_TIMEOUT_MS      5U
#define ESC_MOTOR_POLES              14U

/*
     * KISS telemetry protocol units:
     * voltage       = 0.01 V
     * current       = 0.01 A
     * consumption   = 1 mAh
     * erpm           = 100 eRPM
*/

typedef struct
{
    uint8_t  temperature_c;
    uint16_t voltage_cV;
    uint16_t current_cA;
    uint16_t consumption_mAh;
    uint16_t erpm_div100;

    uint32_t last_update_ms;

    uint32_t packets_ok;
    uint32_t crc_errors;
    uint32_t timeouts;

    bool valid;

} ESCTelemetry_Data_t;

typedef struct
{
    float  temperature_c;
    float voltage_V;
    float current_A;
    uint16_t consumption_mAh;
    uint16_t rpm;

    uint32_t last_update_ms;

    uint32_t packets_ok;
    uint32_t crc_errors;
    uint32_t timeouts;

    bool valid;

} ESCTelemetry_DataFormated_t;

void ESCTelemetry_Init(void);

bool ESCTelemetry_StartReceive(DShot_Rotor_t rotor);

void ESCTelemetry_CancelReceive(void);

void ESCTelemetry_Process(void);

bool ESCTelemetry_IsPending(void);

ESCTelemetry_Data_t ESCTelemetry_GetData(DShot_Rotor_t rotor);

void ESCTelemetry_UART_RxCpltCallback(UART_HandleTypeDef *huart);

ESCTelemetry_DataFormated_t ESCTelemetry_GetDataFormated(DShot_Rotor_t rotor);

void ESCTelemetry_UART_ErrorCallback(UART_HandleTypeDef *huart);

#endif
