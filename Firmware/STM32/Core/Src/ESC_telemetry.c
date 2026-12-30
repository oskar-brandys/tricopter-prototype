#include "esc_telemetry.h"

extern UART_HandleTypeDef huart4;

static uint8_t rx_buffer[ESC_TELEMETRY_FRAME_SIZE];

static volatile bool telemetry_pending = false;

static volatile DShot_Rotor_t pending_rotor = DSHOT_ROTOR_NONE;

static uint32_t request_time_ms = 0U;

static volatile ESCTelemetry_Data_t telemetry[DSHOT_ROTOR_COUNT];

/*
 * KISS ESC telemetry CRC-8
 *
 * Polynomial: 0x07
 * Initial value: 0x00
 */
static uint8_t ESCTelemetry_CalculateCRC(const uint8_t *data, uint8_t length){
    uint8_t crc = 0U;

    for (uint8_t i = 0U; i < length; i++){
        crc ^= data[i];

        for (uint8_t bit = 0U; bit < 8U; bit++){
            if (crc & 0x80U){
                crc = (uint8_t)((crc << 1U) ^ 0x07U);
            }
            else{
                crc <<= 1U;
            }
        }
    }

    return crc;
}

void ESCTelemetry_Init(void){
    telemetry_pending = false;
    pending_rotor = DSHOT_ROTOR_NONE;
    request_time_ms = 0U;

    /*
     * telemetry[] is static, so it is automatically initialized
     * to zero before main().
     */
}

bool ESCTelemetry_StartReceive(DShot_Rotor_t rotor){
    if (rotor < DSHOT_ROTOR_1 || rotor > DSHOT_ROTOR_3){
        return false;
    }

    if (telemetry_pending){
        return false;
    }

    /*
     * Clear a possible UART overrun condition from old/unrequested data.
     */
    __HAL_UART_CLEAR_OREFLAG(&huart4);

    pending_rotor = rotor;
    request_time_ms = HAL_GetTick();
    telemetry_pending = true;

    if (HAL_UART_Receive_DMA(&huart4, rx_buffer, ESC_TELEMETRY_FRAME_SIZE) != HAL_OK){
        telemetry_pending = false;
        pending_rotor = DSHOT_ROTOR_NONE;

        return false;
    }

    return true;
}

void ESCTelemetry_CancelReceive(void){
    if (!telemetry_pending){
        return;
    }

    HAL_UART_AbortReceive(&huart4);

    telemetry_pending = false;
    pending_rotor = DSHOT_ROTOR_NONE;
}

void ESCTelemetry_Process(void){
    if (!telemetry_pending){
        return;
    }

    if ((HAL_GetTick() - request_time_ms) >= ESC_TELEMETRY_TIMEOUT_MS){
        DShot_Rotor_t rotor = pending_rotor;

        HAL_UART_AbortReceive(&huart4);

        telemetry_pending = false;
        pending_rotor = DSHOT_ROTOR_NONE;

        if (rotor >= DSHOT_ROTOR_1 && rotor <= DSHOT_ROTOR_3){
            telemetry[rotor].timeouts++;
            telemetry[rotor].valid = false;
        }
    }
}

bool ESCTelemetry_IsPending(void){
    return telemetry_pending;
}

void ESCTelemetry_UART_RxCpltCallback(UART_HandleTypeDef *huart){
    /*
     * Ignore callbacks from other UARTs, e.g. your ESP UART.
     */
    if (huart->Instance != huart4.Instance){
        return;
    }

    if (!telemetry_pending){
        return;
    }

    DShot_Rotor_t rotor = pending_rotor;

    telemetry_pending = false;
    pending_rotor = DSHOT_ROTOR_NONE;

    /*
     * Byte 9 contains CRC of bytes 0..8.
     */
    uint8_t crc = ESCTelemetry_CalculateCRC(rx_buffer, ESC_TELEMETRY_FRAME_SIZE - 1U);

    if (crc != rx_buffer[9]){
        telemetry[rotor].crc_errors++;
        telemetry[rotor].valid = false;
        return;
    }

    telemetry[rotor].temperature_c = rx_buffer[0];

    telemetry[rotor].voltage_cV = ((uint16_t)rx_buffer[1] << 8U) | (uint16_t)rx_buffer[2];

    telemetry[rotor].current_cA = ((uint16_t)rx_buffer[3] << 8U) | (uint16_t)rx_buffer[4];

    telemetry[rotor].consumption_mAh = ((uint16_t)rx_buffer[5] << 8U) | (uint16_t)rx_buffer[6];

    telemetry[rotor].erpm_div100 = ((uint16_t)rx_buffer[7] << 8U) | (uint16_t)rx_buffer[8];

    telemetry[rotor].last_update_ms = HAL_GetTick();

    telemetry[rotor].packets_ok++;

    telemetry[rotor].valid = true;
}

ESCTelemetry_Data_t ESCTelemetry_GetData(DShot_Rotor_t rotor){
    ESCTelemetry_Data_t result = {0};

    if (rotor < DSHOT_ROTOR_1 || rotor > DSHOT_ROTOR_3){
        return result;
    }

    /*
     * Prevent UART IRQ from modifying the structure
     * halfway through the copy.
     */
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    result = telemetry[rotor];

    if (!primask){
        __enable_irq();
    }

    return result;
}

ESCTelemetry_DataFormated_t ESCTelemetry_GetDataFormated(DShot_Rotor_t rotor){
    ESCTelemetry_DataFormated_t result = {0};

    if (rotor < DSHOT_ROTOR_1 || rotor > DSHOT_ROTOR_3){
        return result;
    }

    /*
     * Prevent UART IRQ from modifying the structure
     * halfway through the copy.
     */
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    result.temperature_c = (float)telemetry[rotor].temperature_c;
    result.voltage_V = (float)telemetry[rotor].voltage_cV/100.0f;
    result.current_A = ((float)telemetry[rotor].current_cA / 100.0f) - 1.69f;
    result.consumption_mAh = telemetry[rotor].consumption_mAh;
    result.rpm = (uint16_t)(((uint32_t)telemetry[rotor].erpm_div100 * 100U) / 7U);
    result.last_update_ms = telemetry[rotor].last_update_ms;
    result.packets_ok = telemetry[rotor].packets_ok;
    result.crc_errors = telemetry[rotor].crc_errors;
    result.timeouts = telemetry[rotor].timeouts;
    result.valid = telemetry[rotor].valid;

    if (!primask){
        __enable_irq();
    }

    return result;
}

void ESCTelemetry_UART_ErrorCallback(UART_HandleTypeDef *huart){
    if (huart->Instance != huart4.Instance){
        return;
    }

    if (!telemetry_pending){
        return;
    }

    DShot_Rotor_t rotor = pending_rotor;

    telemetry_pending = false;
    pending_rotor = DSHOT_ROTOR_NONE;

    if (rotor >= DSHOT_ROTOR_1 && rotor <= DSHOT_ROTOR_3){
        telemetry[rotor].timeouts++;
        telemetry[rotor].valid = false;
    }
}
