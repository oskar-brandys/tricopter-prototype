#include "uart_tx.h"

#include <stddef.h>
#include <string.h>

extern TIM_HandleTypeDef htim2;

// Packet type 1 structure:
//
//  0       sync byte 1                 uint8
//  1       sync byte 2                 uint8
//  2       protocol version            uint8
//  3       packet type                 uint8
//
//  4  - 7  packet number               uint32
//
//  8 - 15  field mask                  uint64
//
// 16 - 17  number of samples           uint16
//
// 18 - 19  bytes per sample            uint16
//
// 20 - 21  payload length              uint16
//
// 22 - 29  packet timestamp_us         uint64
//
// 30 - ... samples
//
// Last 2    CRC-16                     uint16
//
// Packet timestamp is recorded when the first sample is added to the packet

#define DATA_SYNC_1                 0xA5U
#define DATA_SYNC_2                 0x5AU

#define DATA_PROTOCOL_VERSION       1U

#define DATA_PACKET_TYPE_STREAM     1U

#define DATA_HEADER_SIZE            30U

#define DATA_CRC_SIZE               2U

typedef enum{
    FIELD_TYPE_FLOAT32,
    FIELD_TYPE_UINT8,
    FIELD_TYPE_UINT16,
    FIELD_TYPE_UINT32
} DataFieldType;

typedef struct{
    DataMask mask;

    size_t offset;

    DataFieldType type;
} DataFieldDescriptor;

static const DataFieldDescriptor field_descriptors[] = {
    // Sensors

    {DATA_ACC_X_MEAS, offsetof(DataSample, acc_x_meas), FIELD_TYPE_FLOAT32},
    {DATA_ACC_Y_MEAS, offsetof(DataSample, acc_y_meas), FIELD_TYPE_FLOAT32},
    {DATA_ACC_Z_MEAS, offsetof(DataSample, acc_z_meas), FIELD_TYPE_FLOAT32},

    {DATA_GYRO_X_MEAS, offsetof(DataSample, gyro_x_meas), FIELD_TYPE_FLOAT32},
    {DATA_GYRO_Y_MEAS, offsetof(DataSample, gyro_y_meas), FIELD_TYPE_FLOAT32},
    {DATA_GYRO_Z_MEAS, offsetof(DataSample, gyro_z_meas), FIELD_TYPE_FLOAT32},

    {DATA_MAG_X_MEAS, offsetof(DataSample, mag_x_meas), FIELD_TYPE_FLOAT32},
    {DATA_MAG_Y_MEAS, offsetof(DataSample, mag_y_meas), FIELD_TYPE_FLOAT32},
    {DATA_MAG_Z_MEAS, offsetof(DataSample, mag_z_meas), FIELD_TYPE_FLOAT32},

    {DATA_BARO_PRESSURE_MEAS, offsetof(DataSample, baro_pressure_meas), FIELD_TYPE_FLOAT32},

    {DATA_ROTOR_1_SPEED_MEAS, offsetof(DataSample, rotor_1_speed_meas), FIELD_TYPE_UINT16},
    {DATA_ROTOR_2_SPEED_MEAS, offsetof(DataSample, rotor_2_speed_meas), FIELD_TYPE_UINT16},
    {DATA_ROTOR_3_SPEED_MEAS, offsetof(DataSample, rotor_3_speed_meas), FIELD_TYPE_UINT16},

    {DATA_BATTERY_VOLTAGE, offsetof(DataSample, battery_voltage), FIELD_TYPE_FLOAT32},

    {DATA_ESC_CURRENT, offsetof(DataSample, esc_current), FIELD_TYPE_FLOAT32},

    // Estimator

    {DATA_POS_X_EST, offsetof(DataSample, pos_x_est), FIELD_TYPE_FLOAT32},
    {DATA_POS_Y_EST, offsetof(DataSample, pos_y_est), FIELD_TYPE_FLOAT32},
    {DATA_POS_Z_EST, offsetof(DataSample, pos_z_est), FIELD_TYPE_FLOAT32},

    {DATA_ROLL_EST, offsetof(DataSample, roll_est), FIELD_TYPE_FLOAT32},
    {DATA_PITCH_EST, offsetof(DataSample, pitch_est), FIELD_TYPE_FLOAT32},
    {DATA_YAW_EST, offsetof(DataSample, yaw_est), FIELD_TYPE_FLOAT32},

    {DATA_VEL_X_EST, offsetof(DataSample, vel_x_est), FIELD_TYPE_FLOAT32},
    {DATA_VEL_Y_EST, offsetof(DataSample, vel_y_est), FIELD_TYPE_FLOAT32},
    {DATA_VEL_Z_EST, offsetof(DataSample, vel_z_est), FIELD_TYPE_FLOAT32},

    {DATA_P_EST, offsetof(DataSample, p_est), FIELD_TYPE_FLOAT32},
    {DATA_Q_EST, offsetof(DataSample, q_est), FIELD_TYPE_FLOAT32},
    {DATA_R_EST, offsetof(DataSample, r_est), FIELD_TYPE_FLOAT32},

    // Control values

    {DATA_SERVO_ANGLE_CMD, offsetof(DataSample, servo_angle_cmd), FIELD_TYPE_FLOAT32},

    {DATA_ROTOR_1_SPEED_CMD, offsetof(DataSample, rotor_1_speed_cmd), FIELD_TYPE_FLOAT32},
    {DATA_ROTOR_2_SPEED_CMD, offsetof(DataSample, rotor_2_speed_cmd), FIELD_TYPE_FLOAT32},
    {DATA_ROTOR_3_SPEED_CMD, offsetof(DataSample, rotor_3_speed_cmd), FIELD_TYPE_FLOAT32},

    // Controller parameters

    {DATA_FC_MODE, offsetof(DataSample, fc_mode), FIELD_TYPE_UINT8},

    {DATA_FC_P_POS, offsetof(DataSample, fc_P_pos), FIELD_TYPE_FLOAT32},
    {DATA_FC_D_POS, offsetof(DataSample, fc_D_pos), FIELD_TYPE_FLOAT32},

    {DATA_FC_P_ATT, offsetof(DataSample, fc_P_att), FIELD_TYPE_FLOAT32},
    {DATA_FC_D_ATT, offsetof(DataSample, fc_D_att), FIELD_TYPE_FLOAT32}
};

#define FIELD_DESCRIPTOR_COUNT (sizeof(field_descriptors) / sizeof(field_descriptors[0]))

typedef struct{
    uint8_t data[DATA_TX_BUFFER_SIZE];
    size_t length;
    uint16_t sample_count;
    uint16_t sample_size;
    DataMask mask;
} DataBuffer;

// Half-buffers

static DataBuffer buffers[2];

static uint8_t fill_buffer_index = 0;

// UART state

static volatile bool tx_busy = false;

static uint16_t tx_sample_count = 0;

static UART_HandleTypeDef *data_uart = NULL;

// Data transfer state

static DataMask requested_mask = DATA_DEFAULT_MASK;

static uint32_t next_packet_number = 0;

static DataStats stats = {0};

static bool put_u8(uint8_t *buffer, size_t *index, size_t limit, uint8_t value){
    if (*index + 1U > limit){
        return false;
    }
    buffer[(*index)++] = value;
    return true;
}

static bool put_u16(uint8_t *buffer, size_t *index, size_t limit, uint16_t value){
    if (*index + 2U > limit){
        return false;
    }
    buffer[(*index)++] = (uint8_t)value;
    buffer[(*index)++] = (uint8_t)(value >> 8);
    return true;
}

static bool put_u32(uint8_t *buffer, size_t *index, size_t limit, uint32_t value){
    if (*index + 4U > limit){
        return false;
    }
    buffer[(*index)++] = (uint8_t)value;
    buffer[(*index)++] = (uint8_t)(value >> 8);
    buffer[(*index)++] = (uint8_t)(value >> 16);
    buffer[(*index)++] = (uint8_t)(value >> 24);
    return true;
}

static void write_u16_at(uint8_t *buffer, size_t position, uint16_t value){
    buffer[position] = (uint8_t)value;
    buffer[position + 1U] = (uint8_t)(value >> 8);
}

static void write_u32_at(uint8_t *buffer, size_t position, uint32_t value){
    buffer[position] = (uint8_t)value;
    buffer[position + 1U] = (uint8_t)(value >> 8);
    buffer[position + 2U] = (uint8_t)(value >> 16);
    buffer[position + 3U] = (uint8_t)(value >> 24);
}

static void write_u64_at(uint8_t *buffer, size_t position, uint64_t value){
    for (uint8_t i = 0; i < 8U; i++){
        buffer[position + i] = (uint8_t)(value >> (8U * i));
    }
}

static bool put_float(uint8_t *buffer, size_t *index, size_t limit, float value){
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    return put_u32(buffer, index, limit, raw);
}

static uint16_t get_field_size(DataFieldType type){
    switch (type){
        case FIELD_TYPE_FLOAT32:
            return 4U;
        case FIELD_TYPE_UINT8:
            return 1U;
        case FIELD_TYPE_UINT16:
            return 2U;
        case FIELD_TYPE_UINT32:
            return 4U;
        default:
            return 0U;
    }
}

static uint16_t calculate_sample_size(DataMask mask){
    uint16_t size = 0U;
    for (size_t i = 0; i < FIELD_DESCRIPTOR_COUNT; i++){
        if (mask & field_descriptors[i].mask){
            size += get_field_size(field_descriptors[i].type);
        }
    }
    return size;
}

// CRC-16/CCITT-FALSE
//
// Parameters:
//
// Width:       16 bits
// Polynomial:  0x1021
// Init:        0xFFFF
// RefIn:       false
// RefOut:      false
// XorOut:      0x0000
//
// Polynomial:
//
// x^16 + x^12 + x^5 + 1
//
// x^16 is implicit, therefore the stored polynomial is 0x1021.
//
// Each incoming byte is XORed into the upper 8 bits of the CRC.
// Then every bit is processed separately.
//
// If the current highest CRC bit is 1:
//
// CRC = (CRC << 1) XOR 0x1021
//
// Otherwise:
//
// CRC = CRC << 1
//
// CRC arithmetic uses XOR instead of ordinary subtraction.
//
// Standard test:
//
// CRC-16/CCITT-FALSE("123456789") = 0x29B1

static uint16_t crc16_ccitt_false(const uint8_t *data, size_t length){
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < length; i++){
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8U; bit++){
            if (crc & 0x8000U){
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else{
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static bool serialize_field(uint8_t *buffer, size_t *index, size_t limit, const DataSample *data, const DataFieldDescriptor *descriptor){
    const uint8_t *source = (const uint8_t *)data + descriptor->offset;

    switch (descriptor->type){
        case FIELD_TYPE_FLOAT32:{
            float value;
            memcpy(&value, source, sizeof(value));
            return put_float(buffer, index, limit, value);
        }
        case FIELD_TYPE_UINT8:{
            uint8_t value;
            memcpy(&value, source, sizeof(value));
            return put_u8(buffer, index, limit, value);
        }
        case FIELD_TYPE_UINT16:{
            uint16_t value;
            memcpy(&value, source, sizeof(value));
            return put_u16(buffer, index, limit, value);
        }
        case FIELD_TYPE_UINT32:{
            uint32_t value;
            memcpy(&value, source, sizeof(value));
            return put_u32(buffer, index, limit, value);
        }
        default:
            return false;
    }
}

static bool serialize_sample(DataBuffer *buffer, const DataSample *data){
    size_t index = buffer->length;

    // Keep last two bytes free for CRC
    const size_t limit = DATA_TX_BUFFER_SIZE - DATA_CRC_SIZE;

    for (size_t i = 0; i < FIELD_DESCRIPTOR_COUNT; i++){
        const DataFieldDescriptor *field = &field_descriptors[i];
        if (!(buffer->mask & field->mask)){
            continue;
        }
        if (!serialize_field(buffer->data, &index, limit, data, field)){
            return false;
        }
    }
    buffer->length = index;
    return true;
}

static void reset_buffer(uint8_t buffer_index){
    DataBuffer *buffer = &buffers[buffer_index];

    buffer->mask = requested_mask;
    buffer->sample_count = 0U;
    buffer->sample_size = calculate_sample_size(buffer->mask);
    buffer->length = DATA_HEADER_SIZE;

    // Sync bytes
    buffer->data[0] = DATA_SYNC_1;
    buffer->data[1] = DATA_SYNC_2;

    // Protocol version and packet type
    buffer->data[2] = DATA_PROTOCOL_VERSION;
    buffer->data[3] = DATA_PACKET_TYPE_STREAM;

    // Packet number - filled before transfer
    write_u32_at(buffer->data, 4U, 0U);

    // Field mask
    write_u64_at(buffer->data, 8U, buffer->mask);

    // Number of samples
    write_u16_at(buffer->data, 16U, 0U);

    // Bytes per sample
    write_u16_at(buffer->data, 18U, buffer->sample_size);

    // Payload length
    write_u16_at(buffer->data, 20U, 0U);

    // Packet timestamp - filled when first sample is added
    write_u64_at(buffer->data, 22U, 0ULL);
}

static void drop_current_block(void){
    DataBuffer *buffer = &buffers[fill_buffer_index];

    stats.blocks_dropped++;
    stats.samples_dropped += buffer->sample_count;

    // Packet number is still consumed, so receiver can notice that a packet was lost.
    next_packet_number++;

    reset_buffer(fill_buffer_index);
}

static bool send_current_block(bool drop_if_busy){
    DataBuffer *buffer = &buffers[fill_buffer_index];

    if (buffer->sample_count == 0U){
        return true;
    }

    // Other half-buffer is still being transferred
    if (tx_busy){
        if (drop_if_busy){
            drop_current_block();
        }
        return false;
    }

    // Packet number
    uint32_t packet_number = next_packet_number++;
    write_u32_at(buffer->data, 4U, packet_number);

    // Number of samples
    write_u16_at(buffer->data, 16U, buffer->sample_count);

    // Bytes per sample
    write_u16_at(buffer->data, 18U, buffer->sample_size);

    // Payload length
    uint16_t payload_length = (uint16_t)(buffer->length - DATA_HEADER_SIZE);
    write_u16_at(buffer->data, 20U, payload_length);

    uint16_t crc = crc16_ccitt_false(&buffer->data[2], buffer->length - 2U);

    if (buffer->length + DATA_CRC_SIZE > DATA_TX_BUFFER_SIZE){
        stats.blocks_dropped++;
        stats.samples_dropped += buffer->sample_count;

        reset_buffer(fill_buffer_index);

        return false;
    }

    buffer->data[buffer->length++] = (uint8_t)crc;
    buffer->data[buffer->length++] = (uint8_t)(crc >> 8);

    uint8_t transmitting_index = fill_buffer_index;

    tx_sample_count = buffer->sample_count;
    tx_busy = true;

    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(data_uart, buffer->data, (uint16_t)buffer->length);

    if (status != HAL_OK){
        tx_busy = false;

        stats.tx_errors++;
        stats.blocks_dropped++;
        stats.samples_dropped += buffer->sample_count;

        reset_buffer(transmitting_index);

        return false;
    }

    fill_buffer_index = 1U - transmitting_index;

    reset_buffer(fill_buffer_index);

    return true;
}

uint64_t Data_GetTimestampUs(void){
    static uint32_t last_counter = 0U;
    static uint64_t high_part = 0ULL;

    uint32_t counter = __HAL_TIM_GET_COUNTER(&htim2);

    // TIM5 is a 32-bit timer.
    // At 1 MHz it wraps every ~71.6 minutes.
    //
    // Detect the wrap and extend it to 64 bits.
    if (counter < last_counter){
        high_part += (1ULL << 32);
    }

    last_counter = counter;

    return high_part + (uint64_t)counter;
}

void Data_Init(UART_HandleTypeDef *huart){
    data_uart = huart;

    requested_mask = DATA_DEFAULT_MASK;

    fill_buffer_index = 0U;

    tx_busy = false;
    tx_sample_count = 0U;

    next_packet_number = 0U;

    memset(&stats, 0, sizeof(stats));

    reset_buffer(0U);
    reset_buffer(1U);
}

void Data_SetMask(DataMask mask){
    requested_mask = mask & DATA_ALL;

    DataBuffer *buffer = &buffers[fill_buffer_index];

    if (buffer->sample_count == 0U){
        reset_buffer(fill_buffer_index);
    }
}

DataMask Data_GetMask(void){
    return requested_mask;
}

bool Data_RecordSample(const DataSample *data){
    if (data_uart == NULL || data == NULL){
        return false;
    }

    bool no_drop = true;

    DataBuffer *buffer = &buffers[fill_buffer_index];

    // Check if at least one sample can fit into packet
    if (DATA_HEADER_SIZE + buffer->sample_size + DATA_CRC_SIZE > DATA_TX_BUFFER_SIZE){
        stats.samples_dropped++;

        return false;
    }

    if (buffer->length + buffer->sample_size + DATA_CRC_SIZE > DATA_TX_BUFFER_SIZE){
        if (!send_current_block(true)){
            no_drop = false;
        }

        buffer = &buffers[fill_buffer_index];
    }

    if (buffer->sample_count == 0U){
        write_u64_at(buffer->data, 22U, Data_GetTimestampUs());
    }

    // Add sample
    if (!serialize_sample(buffer, data)){
        stats.samples_dropped++;

        return false;
    }

    buffer->sample_count++;
    stats.samples_recorded++;

    // Desired packet sample count reached
    if (buffer->sample_count >= DATA_SAMPLES_PER_BLOCK){
        if (!send_current_block(true)){
            no_drop = false;
        }
    }

    return no_drop;
}

bool Data_Flush(void){
    return send_current_block(false);
}

bool Data_IsTxBusy(void){
    return tx_busy;
}

void Data_OnUartTxComplete(UART_HandleTypeDef *huart){
    if (huart != data_uart || !tx_busy){
        return;
    }

    stats.blocks_transmitted++;
    stats.samples_transmitted += tx_sample_count;

    tx_sample_count = 0U;
    tx_busy = false;
}

void Data_OnUartError(UART_HandleTypeDef *huart){
    if (huart != data_uart){
        return;
    }

    // USART3 is full-duplex:
    //
    // STM -> ESP = telemetry TX
    // ESP -> STM = command RX
    //
    // PE / NE / FE / ORE are receive-side errors.
    // They MUST NOT modify telemetry TX state.
    if ((huart->ErrorCode & HAL_UART_ERROR_DMA) == 0U){
        return;
    }

    // HAL_UART_ERROR_DMA can originate from either RX DMA or TX DMA.
    // Only handle it here if the TX DMA itself reports an error.
    if (huart->hdmatx == NULL){
        return;
    }

    if (HAL_DMA_GetError(huart->hdmatx) == HAL_DMA_ERROR_NONE){
        return;
    }

    // This is an actual telemetry TX DMA error.
    stats.tx_errors++;

    if (tx_busy){
        stats.blocks_dropped++;
        stats.samples_dropped += tx_sample_count;
    }

    tx_sample_count = 0U;
    tx_busy = false;
}

DataStats Data_GetStats(void){
    DataStats copy;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    copy = stats;

    if (!primask){
        __enable_irq();
    }

    return copy;
}

void Data_ResetStats(void){
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    memset(&stats, 0, sizeof(stats));

    if (!primask){
        __enable_irq();
    }
}
