#ifndef UART_RX_H_
#define UART_RX_H_

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#define UART_RX_SYNC_1              0xA5U
#define UART_RX_SYNC_2              0x5AU

#define UART_RX_PROTOCOL_VERSION    1U

/*
 * Maximum payload of one command packet.
 *
 * Current largest packet (OPEN_LOOP_ALL) needs only 16 bytes,
 * but 256 gives plenty of room for future parameter and
 * trajectory-related commands.
 */
#define UART_RX_MAX_PAYLOAD_SIZE    256U


/*
 * Circular DMA receive buffer.
 *
 * 4096 bytes corresponds to approximately:
 *
 * 40.96 ms at 1 Mbaud
 *  8.19 ms at 5 Mbaud
 */
#define UART_RX_DMA_BUFFER_SIZE     4096U

// Message types

typedef enum
{
    UART_RX_MSG_SET_MODE                  = 0x10U,
    UART_RX_MSG_SET_ARM_STATE             = 0x11U,

    UART_RX_MSG_OPEN_LOOP_ROTOR           = 0x20U,
    UART_RX_MSG_OPEN_LOOP_SERVO           = 0x21U,
    UART_RX_MSG_OPEN_LOOP_ALL             = 0x22U,

    UART_RX_MSG_CLOSED_LOOP_1_SETPOINT    = 0x30U,
    UART_RX_MSG_SET_THRUST_SCALE          = 0x31U

} UART_RX_MessageType_t;

// Decoded frame

typedef struct
{
    uint8_t version;
    uint8_t type;

    uint32_t sequence;

    uint16_t payload_length;

    uint8_t payload[UART_RX_MAX_PAYLOAD_SIZE];

} UART_RX_Frame_t;


// Statistics

typedef struct
{
    uint32_t bytes_received;

    uint32_t frames_ok;

    uint32_t crc_errors;
    uint32_t length_errors;
    uint32_t version_errors;

} UART_RX_Stats_t;

/*
 * Starts circular DMA reception.
 *
 * Returns false if UART/DMA is invalid or DMA reception
 * could not be started.
 */

bool UART_RX_Init(UART_HandleTypeDef *huart);

bool UART_RX_GetFrame(UART_RX_Frame_t *frame);

void UART_RX_ResetParser(void);

UART_RX_Stats_t UART_RX_GetStats(void);

void UART_RX_UART_ErrorCallback(UART_HandleTypeDef *huart);

#endif
