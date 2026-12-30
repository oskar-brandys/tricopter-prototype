#include "UART_RX.h"

#include <string.h>

// Internal constants

// Frame:
//
// [0]      sync 1
// [1]      sync 2
// [2]      version
// [3]      type
// [4..7]   sequence
// [8..9]   payload length
// [10..]   payload
// [end-2]  CRC low byte
// [end-1]  CRC high byte

#define UART_RX_FIXED_HEADER_SIZE   10U
#define UART_RX_CRC_SIZE             2U

#define UART_RX_MAX_FRAME_SIZE (UART_RX_FIXED_HEADER_SIZE + UART_RX_MAX_PAYLOAD_SIZE + UART_RX_CRC_SIZE)

#define UART_RX_RECOVERY_GUARD_MS    100U

// Parser state

typedef enum{
    PARSER_WAIT_SYNC_1 = 0,
    PARSER_WAIT_SYNC_2,
    PARSER_RECEIVING_FRAME
} ParserState_t;

// Internal variables

static UART_HandleTypeDef *rx_uart = NULL;

// DMA writes continuously into this array.
static uint8_t dma_buffer[UART_RX_DMA_BUFFER_SIZE];

// Position up to which software has already consumed DMA data.
static uint16_t dma_read_position = 0U;

// Temporary protocol frame assembly buffer.
static uint8_t frame_buffer[UART_RX_MAX_FRAME_SIZE];

static uint16_t frame_index = 0U;
static uint16_t expected_frame_size = 0U;

static ParserState_t parser_state = PARSER_WAIT_SYNC_1;

static UART_RX_Stats_t stats;

// Set by HAL_UART_ErrorCallback() when HAL aborts the RX DMA
// because of a UART reception error.
//
// Actual DMA restart is done later from normal program context,
// not from inside the interrupt callback.
static volatile bool uart_recovery_pending = false;

static volatile uint32_t uart_error_flags = HAL_UART_ERROR_NONE;

static volatile uint32_t uart_last_error_time_ms = 0U;

// Little-endian helpers

static uint16_t read_u16_le(const uint8_t *data){
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint32_t read_u32_le(const uint8_t *data){
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

// CRC-16 / CCITT-FALSE
//
// Polynomial: 0x1021
// Init:       0xFFFF
// RefIn:      false
// RefOut:     false
// XorOut:     0x0000
//
// Standard test:
//
// "123456789" -> 0x29B1

static uint16_t crc16_ccitt_false(const uint8_t *data, size_t length){
    uint16_t crc = 0xFFFFU;

    for (size_t i = 0U; i < length; i++){
        crc ^= (uint16_t)data[i] << 8;

        for (uint8_t bit = 0U; bit < 8U; bit++){
            if ((crc & 0x8000U) != 0U){
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else{
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

// Parser reset

static void parser_reset(void){
    parser_state = PARSER_WAIT_SYNC_1;

    frame_index = 0U;
    expected_frame_size = 0U;
}

// Reset parser, but remember an A5 byte if the last byte
// of a failed frame could already be the start of a new one.
static void parser_resync(uint8_t last_byte){
    parser_reset();

    if (last_byte == UART_RX_SYNC_1){
        frame_buffer[0] = UART_RX_SYNC_1;

        frame_index = 1U;

        parser_state = PARSER_WAIT_SYNC_2;
    }
}

// Feed one byte into frame parser

static bool parser_feed_byte(uint8_t byte, UART_RX_Frame_t *frame){
    switch (parser_state){
        // Waiting for first sync byte: 0xA5

        case PARSER_WAIT_SYNC_1:{
            if (byte == UART_RX_SYNC_1){
                frame_buffer[0] = byte;
                frame_index = 1U;

                parser_state = PARSER_WAIT_SYNC_2;
            }

            return false;
        }

        // Waiting for second sync byte: 0x5A

        case PARSER_WAIT_SYNC_2:{
            if (byte == UART_RX_SYNC_2){
                frame_buffer[1] = byte;
                frame_index = 2U;

                parser_state = PARSER_RECEIVING_FRAME;
            }
            else if (byte == UART_RX_SYNC_1){
                // Sequence:
                //
                // A5 A5 5A
                //
                // The second A5 may be the actual start.
                frame_buffer[0] = UART_RX_SYNC_1;

                frame_index = 1U;
            }
            else{
                parser_reset();
            }

            return false;
        }

        // Receiving header / payload / CRC

        case PARSER_RECEIVING_FRAME:{
            // Safety guard.
            if (frame_index >= UART_RX_MAX_FRAME_SIZE){
                stats.length_errors++;

                parser_resync(byte);

                return false;
            }

            frame_buffer[frame_index++] = byte;

            // Once byte 9 has arrived, the complete fixed
            // header is available.
            if (frame_index == UART_RX_FIXED_HEADER_SIZE){
                // Validate protocol version immediately.
                if (frame_buffer[2] != UART_RX_PROTOCOL_VERSION){
                    stats.version_errors++;

                    parser_resync(byte);

                    return false;
                }

                uint16_t payload_length = read_u16_le(&frame_buffer[8]);

                if (payload_length > UART_RX_MAX_PAYLOAD_SIZE){
                    stats.length_errors++;

                    parser_resync(byte);

                    return false;
                }

                expected_frame_size = UART_RX_FIXED_HEADER_SIZE + payload_length + UART_RX_CRC_SIZE;
            }

            // Header has not yet been completed.
            if (expected_frame_size == 0U){
                return false;
            }

            // Still waiting for payload / CRC.
            if (frame_index < expected_frame_size){
                return false;
            }

            // Something went badly wrong with frame length.
            if (frame_index > expected_frame_size){
                stats.length_errors++;

                parser_resync(byte);

                return false;
            }

            // Complete candidate frame received.

            uint16_t received_crc = read_u16_le(&frame_buffer[expected_frame_size - UART_RX_CRC_SIZE]);

            // CRC covers:
            //
            // version
            // type
            // sequence
            // payload length
            // payload
            //
            // Sync bytes and CRC bytes are excluded.
            uint16_t calculated_crc = crc16_ccitt_false(&frame_buffer[2], expected_frame_size - 2U - UART_RX_CRC_SIZE);

            if (received_crc != calculated_crc){
                stats.crc_errors++;

                parser_resync(byte);

                return false;
            }

            // Frame is valid.

            frame->version = frame_buffer[2];

            frame->type = frame_buffer[3];

            frame->sequence = read_u32_le(&frame_buffer[4]);

            frame->payload_length = read_u16_le(&frame_buffer[8]);

            if (frame->payload_length > 0U){
                memcpy(frame->payload, &frame_buffer[UART_RX_FIXED_HEADER_SIZE], frame->payload_length);
            }

            stats.frames_ok++;

            parser_reset();

            return true;
        }

        default:{
            parser_reset();

            return false;
        }
    }
}

// DMA write position

static uint16_t get_dma_write_position(void){
    // NDTR tells us how many bytes remain before DMA reaches
    // the end of its circular buffer.

    uint32_t remaining = __HAL_DMA_GET_COUNTER(rx_uart->hdmarx);

    uint32_t position = UART_RX_DMA_BUFFER_SIZE - remaining;

    // At the exact circular reload boundary NDTR may briefly
    // produce a position equal to buffer size.
    if (position >= UART_RX_DMA_BUFFER_SIZE){
        position = 0U;
    }

    return (uint16_t)position;
}

// UART / DMA recovery

static bool restart_rx_dma(void){
    if (rx_uart == NULL){
        return false;
    }

    if (rx_uart->hdmarx == NULL){
        return false;
    }

    // Make absolutely sure the old receive operation is gone.
    //
    // HAL will normally already have aborted it before invoking
    // HAL_UART_ErrorCallback(), but doing this here makes the
    // recovery deterministic.
    (void)HAL_UART_AbortReceive(rx_uart);

    // On STM32F4, PE / FE / NE / ORE are cleared by the
    // SR -> DR read sequence performed by this macro.
    __HAL_UART_CLEAR_OREFLAG(rx_uart);

    // Anything assembled before the UART error is untrustworthy.
    parser_reset();

    // DMA starts again from dma_buffer[0].
    dma_read_position = 0U;

    // Start a new continuous circular DMA reception.
    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(rx_uart, dma_buffer, UART_RX_DMA_BUFFER_SIZE);

    if (status != HAL_OK){
        return false;
    }

    return true;
}

// Public API

bool UART_RX_Init(UART_HandleTypeDef *huart){
    if (huart == NULL){
        return false;
    }

    if (huart->hdmarx == NULL){
        return false;
    }

    // This implementation expects circular DMA.
    if (huart->hdmarx->Init.Mode != DMA_CIRCULAR){
        return false;
    }

    rx_uart = huart;

    dma_read_position = 0U;

    parser_reset();

    uart_recovery_pending = false;
    uart_error_flags = HAL_UART_ERROR_NONE;

    memset(&stats, 0, sizeof(stats));

    // Start one continuous circular DMA reception.
    //
    // We DO NOT repeatedly restart the DMA.
    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(rx_uart, dma_buffer, UART_RX_DMA_BUFFER_SIZE);

    if (status != HAL_OK){
        rx_uart = NULL;

        return false;
    }

    return true;
}

bool UART_RX_GetFrame(UART_RX_Frame_t *frame){
    if (frame == NULL){
        return false;
    }

    if (rx_uart == NULL){
        return false;
    }

    // Circular RX DMA should remain BUSY forever after UART_RX_Init().
    //
    // If either HAL's UART RX state or the DMA state says otherwise,
    // schedule recovery even if no error callback was observed.
    if (!uart_recovery_pending){
        bool uart_rx_not_running = rx_uart->RxState != HAL_UART_STATE_BUSY_RX;

        bool dma_rx_not_running = rx_uart->hdmarx->State != HAL_DMA_STATE_BUSY;

        if (uart_rx_not_running || dma_rx_not_running){
            uart_last_error_time_ms = HAL_GetTick();

            uart_recovery_pending = true;
        }
    }

    // HAL stops DMA reception after a blocking UART error.
    // Restart it here in normal program context.
    if (uart_recovery_pending){
        uint32_t now = HAL_GetTick();

        // ESP may still be rebooting and its UART TX line may still be
        // unstable. Do absolutely nothing until the line has had time
        // to settle.
        if ((uint32_t)(now - uart_last_error_time_ms) < UART_RX_RECOVERY_GUARD_MS){
            return false;
        }

        // Try exactly once after the guard interval.
        if (restart_rx_dma()){
            uart_recovery_pending = false;

            uart_error_flags = HAL_UART_ERROR_NONE;
        }
        else{
            // Do not hammer HAL_UART_Receive_DMA() every main-loop iteration.
            // Wait another complete guard interval before trying again.
            uart_last_error_time_ms = now;
        }

        return false;
    }

    // Snapshot where DMA is currently writing.
    //
    // DMA may continue receiving afterwards; that's okay.
    // We only process up to this snapshot during this call.
    uint16_t dma_write_position = get_dma_write_position();

    // No new data.
    if (dma_read_position == dma_write_position){
        return false;
    }

    // Consume new bytes until:
    //
    // 1. one valid frame is found, or
    // 2. we reach DMA's write position.
    while (dma_read_position != dma_write_position){
        uint8_t byte = dma_buffer[dma_read_position];

        dma_read_position++;

        if (dma_read_position >= UART_RX_DMA_BUFFER_SIZE){
            dma_read_position = 0U;
        }

        stats.bytes_received++;

        if (parser_feed_byte(byte, frame)){
            return true;
        }
    }

    return false;
}

void UART_RX_ResetParser(void){
    parser_reset();
}

UART_RX_Stats_t UART_RX_GetStats(void){
    return stats;
}

void UART_RX_UART_ErrorCallback(UART_HandleTypeDef *huart){
    if (huart != rx_uart){
        return;
    }

    uint32_t error = huart->ErrorCode;

    // UART line errors are receive-side errors.
    bool rx_line_error = (error & (HAL_UART_ERROR_PE | HAL_UART_ERROR_NE | HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE)) != 0U;

    // HAL_UART_ERROR_DMA alone does not tell us whether RX or TX DMA
    // failed, so inspect RX DMA specifically.
    bool rx_dma_error = false;

    if ((error & HAL_UART_ERROR_DMA) != 0U && huart->hdmarx != NULL){
        rx_dma_error = HAL_DMA_GetError(huart->hdmarx) != HAL_DMA_ERROR_NONE;
    }

    // Ignore errors that do not belong to the receive side.
    if (!rx_line_error && !rx_dma_error){
        return;
    }

    uart_error_flags |= error;

    // HAL_GetTick() is safe for obtaining the current millisecond tick here.
    // We are only storing the value; no waiting occurs inside the callback.
    uart_last_error_time_ms = HAL_GetTick();

    uart_recovery_pending = true;
}
