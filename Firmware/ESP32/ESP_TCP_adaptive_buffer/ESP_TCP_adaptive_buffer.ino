#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>
#include <sys/socket.h>
#include <errno.h>
#include <stdlib.h>
#include "esp_timer.h"
#include "driver/uart.h"

// WIFI
const char *WIFI_SSID = "";
const char *WIFI_PASSWORD = "";

// STM UART

// STM USART3_TX -> ESP GPIO0 / RX
// STM USART3_RX <- ESP GPIO1 / TX

#define STM_RX_PIN          0
#define STM_TX_PIN          1

#define STM_BAUD_RATE       1000000

#define STM_TELEMETRY_LOSS_TIMEOUT_MS    2000U

#define STM_RX_FIFO_THRESHOLD              32U
#define STM_RX_TIMEOUT_SYMBOLS               2U

HardwareSerial STMSerial(1);

// STM COMMAND ACK PIN

// STM CMD_ACK -> ESP GPIO20
// HIGH pulse: ~20 ms = ACK, ~80 ms = NAK

#define STM_ACK_PIN                 20

#define ACK_MIN_VALID_US            5000UL
#define ACK_ACCEPTED_MAX_US         50000UL

// TCP response: 0x06 = ACK, 0x15 = NAK

#define TCP_ACK_ACCEPTED            0x06U
#define TCP_ACK_REJECTED            0x15U

// ACK INTERRUPT STATE

static volatile uint64_t ack_rise_time_us = 0ULL;

static volatile uint32_t ack_pulse_time_us = 0U;

static volatile bool ack_pulse_ready = false;

// COMMAND RESPONSE QUEUE

#define COMMAND_RESPONSE_QUEUE_SIZE       16U

static uint8_t command_response_queue[COMMAND_RESPONSE_QUEUE_SIZE];

static size_t command_response_head = 0U;
static size_t command_response_tail = 0U;
static size_t command_response_count = 0U;

static uint32_t command_response_dropped = 0U;

// Forward declarations
static void clear_command_response_queue();
static bool queue_command_response(uint8_t response);
static void send_pending_command_responses();
static bool allocate_telemetry_buffer();
static void clear_telemetry_buffer();
static size_t telemetry_buffer_write(const uint8_t *data, size_t length);

// TCP

#define TELEMETRY_PORT      5000
#define COMMAND_PORT        5001

WiFiServer telemetry_server(TELEMETRY_PORT);

WiFiServer command_server(COMMAND_PORT);

WiFiClient telemetry_client;

WiFiClient command_client;

// UDP DISCOVERY

#define DISCOVERY_PORT      5002

#define DISCOVERY_REQUEST   "TRICOPTER_DISCOVER_V1"

#define DISCOVERY_RESPONSE  "TRICOPTER_ESP_V1"

#define STATS_REQUEST       "TRICOPTER_STATS_V1"
#define STATS_RESPONSE      "TRICOPTER_STATS_V1"

WiFiUDP discovery_udp;

// PROCESSING BUDGETS

// UART RX byte budget per call
#define STM_RX_BUDGET              16384U

#define STM_RX_CHUNK_SIZE           2048U

// UART RX buffer: ~0.32 s at 1 Mbaud (8N1)
#define STM_UART_RX_BUFFER_SIZE    32768U

// TCP telemetry byte budget per call
#define TELEMETRY_TX_BUDGET        32768U

// Maximum non-blocking TCP send size
#define TELEMETRY_TX_CHUNK_SIZE      4096U

#define COMMAND_RX_BUDGET             256U

// TELEMETRY BUFFER

// Queue complete CRC-valid packets; drop whole packets if full
// Allocate after Wi-Fi and UART initialization
#define TELEMETRY_BUFFER_ABSOLUTE_MIN_SIZE   32768U
#define TELEMETRY_BUFFER_PREFERRED_MIN_SIZE  65536U
#define TELEMETRY_BUFFER_MAX_SIZE           262144U
#define TELEMETRY_BUFFER_ALLOC_STEP           4096U

// Reserve at least 96 KiB and use at most half the free heap
#define TELEMETRY_HEAP_RESERVE               98304U
#define TELEMETRY_MAX_FREE_HEAP_FRACTION_NUM     1U
#define TELEMETRY_MAX_FREE_HEAP_FRACTION_DEN     2U
#define TELEMETRY_MAX_ALLOC_GUARD             8192U

static uint8_t *telemetry_buffer = nullptr;
static size_t telemetry_buffer_size = 0U;
static uint32_t telemetry_buffer_alloc_failures = 0U;

static size_t telemetry_head = 0U;

static size_t telemetry_tail = 0U;

static size_t telemetry_count = 0U;

static uint32_t telemetry_bytes_dropped = 0U;

// Stale telemetry discarded without a connected client (not an error)
static uint32_t telemetry_bytes_discarded_no_client = 0U;

// Peak ring buffer occupancy
static size_t telemetry_high_water = 0U;

static uint32_t last_stm_telemetry_byte_ms = 0U;

static bool stm_telemetry_seen = false;

// STM TELEMETRY INGRESS CHECKER

// Validate STM telemetry before TCP forwarding
// Packet: sync [0..1], version [2], type [3], header [4..29], payload [30..], CRC [last 2]
// CRC-16/CCITT-FALSE covers bytes 2 through the end of the payload
#define STM_TLM_SYNC_1                 0xA5U
#define STM_TLM_SYNC_2                 0x5AU
#define STM_TLM_PROTOCOL_VERSION       1U
#define STM_TLM_PACKET_TYPE_STREAM     1U
#define STM_TLM_HEADER_SIZE            30U
#define STM_TLM_CRC_SIZE               2U
#define STM_TLM_MAX_PACKET_SIZE        2048U
#define STM_TLM_PARSER_GAP_RESET_MS    100U

typedef enum{
    STM_TLM_WAIT_SYNC_1 = 0,
    STM_TLM_WAIT_SYNC_2,
    STM_TLM_RECEIVING
} StmTelemetryParserState;

static StmTelemetryParserState stm_tlm_parser_state = STM_TLM_WAIT_SYNC_1;
static uint8_t stm_tlm_frame[STM_TLM_MAX_PACKET_SIZE];
static size_t stm_tlm_frame_length = 0U;
static size_t stm_tlm_expected_length = 0U;
static uint32_t stm_tlm_last_byte_ms = 0U;

static uint32_t stm_tlm_packets_ok = 0U;
static uint32_t stm_tlm_crc_errors = 0U;
static uint32_t stm_tlm_format_errors = 0U;

// UART configuration diagnostics
static size_t stm_uart_rx_buffer_actual = 0U;
static int32_t stm_uart_fifo_config_result = 0;
static int32_t stm_uart_timeout_config_result = 0;

static uint16_t stm_tlm_crc16_ccitt_false(const uint8_t *data, size_t length){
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

static void stm_tlm_parser_reset(){
    stm_tlm_parser_state = STM_TLM_WAIT_SYNC_1;
    stm_tlm_frame_length = 0U;
    stm_tlm_expected_length = 0U;
}

static void stm_tlm_parser_resync(uint8_t last_byte){
    stm_tlm_parser_reset();

    if (last_byte == STM_TLM_SYNC_1){
        stm_tlm_frame[0] = STM_TLM_SYNC_1;
        stm_tlm_frame_length = 1U;
        stm_tlm_parser_state = STM_TLM_WAIT_SYNC_2;
    }
}

static void stm_tlm_feed_byte(uint8_t byte){
    switch (stm_tlm_parser_state){
        case STM_TLM_WAIT_SYNC_1:{
            if (byte == STM_TLM_SYNC_1){
                stm_tlm_frame[0] = byte;
                stm_tlm_frame_length = 1U;
                stm_tlm_parser_state = STM_TLM_WAIT_SYNC_2;
            }
            return;
        }

        case STM_TLM_WAIT_SYNC_2:{
            if (byte == STM_TLM_SYNC_2){
                stm_tlm_frame[1] = byte;
                stm_tlm_frame_length = 2U;
                stm_tlm_expected_length = 0U;
                stm_tlm_parser_state = STM_TLM_RECEIVING;
            }
            else if (byte == STM_TLM_SYNC_1){
                stm_tlm_frame[0] = byte;
                stm_tlm_frame_length = 1U;
            }
            else{
                stm_tlm_parser_reset();
            }
            return;
        }

        case STM_TLM_RECEIVING:{
            if (stm_tlm_frame_length >= STM_TLM_MAX_PACKET_SIZE){
                stm_tlm_format_errors++;
                stm_tlm_parser_resync(byte);
                return;
            }

            stm_tlm_frame[stm_tlm_frame_length++] = byte;

            if (stm_tlm_frame_length == STM_TLM_HEADER_SIZE){
                if (stm_tlm_frame[2] != STM_TLM_PROTOCOL_VERSION || stm_tlm_frame[3] != STM_TLM_PACKET_TYPE_STREAM){
                    stm_tlm_format_errors++;
                    stm_tlm_parser_resync(byte);
                    return;
                }

                uint16_t payload_length = (uint16_t)stm_tlm_frame[20] | ((uint16_t)stm_tlm_frame[21] << 8);

                stm_tlm_expected_length = STM_TLM_HEADER_SIZE + (size_t)payload_length + STM_TLM_CRC_SIZE;

                if (stm_tlm_expected_length < (STM_TLM_HEADER_SIZE + STM_TLM_CRC_SIZE) || stm_tlm_expected_length > STM_TLM_MAX_PACKET_SIZE){
                    stm_tlm_format_errors++;
                    stm_tlm_parser_resync(byte);
                    return;
                }
            }

            if (stm_tlm_expected_length != 0U && stm_tlm_frame_length == stm_tlm_expected_length){
                uint16_t received_crc = (uint16_t)stm_tlm_frame[stm_tlm_expected_length - 2U] | ((uint16_t)stm_tlm_frame[stm_tlm_expected_length - 1U] << 8);

                uint16_t calculated_crc = stm_tlm_crc16_ccitt_false(&stm_tlm_frame[2], stm_tlm_expected_length - 4U);

                if (received_crc == calculated_crc){
                    stm_tlm_packets_ok++;

                    // Queue valid packets without blocking UART reception
                    telemetry_buffer_write(stm_tlm_frame, stm_tlm_expected_length);
                }
                else{
                    // Discard corrupt packets; packet numbers expose gaps
                    stm_tlm_crc_errors++;
                }

                stm_tlm_parser_reset();
            }

            return;
        }
    }
}

static void stm_tlm_feed(const uint8_t *data, size_t length){
    if (data == nullptr || length == 0U){
        return;
    }

    uint32_t now = millis();

    if (stm_tlm_last_byte_ms != 0U && (uint32_t)(now - stm_tlm_last_byte_ms) > STM_TLM_PARSER_GAP_RESET_MS){
        // Discard partial frames after a long gap
        stm_tlm_parser_reset();
    }

    stm_tlm_last_byte_ms = now;

    for (size_t i = 0U; i < length; i++){
        stm_tlm_feed_byte(data[i]);
    }
}

// DEBUG COUNTERS

static uint32_t stm_bytes_received = 0U;

static uint32_t telemetry_tcp_bytes_sent = 0U;

static uint32_t command_tcp_bytes_received = 0U;

static uint32_t command_uart_bytes_sent = 0U;

static uint32_t ack_accepted_count = 0U;

static uint32_t ack_rejected_count = 0U;

static uint32_t ack_invalid_count = 0U;

static uint32_t ack_tcp_bytes_sent = 0U;

static uint32_t last_debug_time = 0U;

// ACK GPIO INTERRUPT

void ARDUINO_ISR_ATTR ack_pin_isr(){
    // ISR: no logging, networking or delays

    int level = digitalRead(STM_ACK_PIN);

    uint64_t now_us = (uint64_t)esp_timer_get_time();

    // RISING EDGE

    if (level == HIGH){
        ack_rise_time_us = now_us;

        return;
    }

    // FALLING EDGE

    if (ack_rise_time_us != 0ULL){
        uint64_t pulse_length = now_us - ack_rise_time_us;

        ack_pulse_time_us = (uint32_t)pulse_length;

        ack_rise_time_us = 0ULL;

        ack_pulse_ready = true;
    }
}

// TELEMETRY BUFFER

static bool allocate_telemetry_buffer(){
    if (telemetry_buffer != nullptr && telemetry_buffer_size > 0U){
        return true;
    }

    const size_t free_heap = ESP.getFreeHeap();

    const size_t max_alloc = ESP.getMaxAllocHeap();

    size_t limit_from_reserve = 0U;

    if (free_heap > TELEMETRY_HEAP_RESERVE){
        limit_from_reserve = free_heap - TELEMETRY_HEAP_RESERVE;
    }

    const size_t limit_from_fraction = (free_heap * TELEMETRY_MAX_FREE_HEAP_FRACTION_NUM) / TELEMETRY_MAX_FREE_HEAP_FRACTION_DEN;

    size_t limit_from_largest_block = 0U;

    if (max_alloc > TELEMETRY_MAX_ALLOC_GUARD){
        limit_from_largest_block = max_alloc - TELEMETRY_MAX_ALLOC_GUARD;
    }

    size_t candidate = limit_from_reserve;

    if (candidate > limit_from_fraction){
        candidate = limit_from_fraction;
    }

    if (candidate > limit_from_largest_block){
        candidate = limit_from_largest_block;
    }

    if (candidate > TELEMETRY_BUFFER_MAX_SIZE){
        candidate = TELEMETRY_BUFFER_MAX_SIZE;
    }

    candidate = (candidate / TELEMETRY_BUFFER_ALLOC_STEP) * TELEMETRY_BUFFER_ALLOC_STEP;

    // Retry allocation in 4 KiB steps if fragmented
    while (candidate >= TELEMETRY_BUFFER_ABSOLUTE_MIN_SIZE){
        telemetry_buffer = (uint8_t *)malloc(candidate);

        if (telemetry_buffer != nullptr){
            telemetry_buffer_size = candidate;
            clear_telemetry_buffer();
            return true;
        }

        telemetry_buffer_alloc_failures++;

        if (candidate < TELEMETRY_BUFFER_ABSOLUTE_MIN_SIZE + TELEMETRY_BUFFER_ALLOC_STEP){
            break;
        }

        candidate -= TELEMETRY_BUFFER_ALLOC_STEP;
    }

    telemetry_buffer = nullptr;
    telemetry_buffer_size = 0U;
    return false;
}

static void clear_telemetry_buffer(){
    telemetry_head = 0U;

    telemetry_tail = 0U;

    telemetry_count = 0U;
}

// Drain stale UART data before a new client or while disconnected
static void discard_waiting_stm_telemetry(){
    static uint8_t discard_chunk[STM_RX_CHUNK_SIZE];

    while (STMSerial.available() > 0){
        int available = STMSerial.available();

        if (available <= 0){
            break;
        }

        size_t to_read = (size_t)available;

        if (to_read > STM_RX_CHUNK_SIZE){
            to_read = STM_RX_CHUNK_SIZE;
        }

        size_t received = STMSerial.readBytes(discard_chunk, to_read);

        if (received == 0U){
            break;
        }

        telemetry_bytes_discarded_no_client += (uint32_t)received;
    }
}

// Store a whole packet or drop it; return bytes stored
static size_t telemetry_buffer_write(const uint8_t *data, size_t length){
    if (data == nullptr || length == 0U || telemetry_buffer == nullptr || telemetry_buffer_size == 0U){
        telemetry_bytes_dropped += (uint32_t)length;

        return 0U;
    }

    size_t free_space = telemetry_buffer_size - telemetry_count;

    if (length > free_space){
        // Drop whole packets without blocking UART reception
        telemetry_bytes_dropped += (uint32_t)length;

        return 0U;
    }

    if (length == 0U){
        return 0U;
    }

    // Write up to the ring boundary
    size_t first_part = telemetry_buffer_size - telemetry_head;

    if (first_part > length){
        first_part = length;
    }

    memcpy(&telemetry_buffer[telemetry_head], data, first_part);

    telemetry_head += first_part;

    if (telemetry_head >= telemetry_buffer_size){
        telemetry_head = 0U;
    }

    // Write remaining bytes after wraparound
    size_t remaining = length - first_part;

    if (remaining > 0U){
        memcpy(&telemetry_buffer[telemetry_head], &data[first_part], remaining);

        telemetry_head += remaining;

        if (telemetry_head >= telemetry_buffer_size){
            telemetry_head -= telemetry_buffer_size;
        }
    }

    telemetry_count += length;

    if (telemetry_count > telemetry_high_water){
        telemetry_high_water = telemetry_count;
    }

    return length;
}

// UDP DISCOVERY

static void handle_discovery(){
    int packet_size = discovery_udp.parsePacket();

    if (packet_size <= 0){
        return;
    }

    char buffer[64];

    int length = discovery_udp.read(buffer, sizeof(buffer) - 1U);

    if (length <= 0){
        return;
    }

    buffer[length] = '\0';

    if (strcmp(buffer, STATS_REQUEST) == 0){
        discovery_udp.beginPacket(discovery_udp.remoteIP(), discovery_udp.remotePort());

        discovery_udp.print(STATS_RESPONSE);
        discovery_udp.print("|");
        discovery_udp.print(stm_tlm_packets_ok);
        discovery_udp.print("|");
        discovery_udp.print(stm_tlm_crc_errors);
        discovery_udp.print("|");
        discovery_udp.print(stm_tlm_format_errors);
        discovery_udp.print("|");
        discovery_udp.print(stm_bytes_received);
        discovery_udp.print("|");
        discovery_udp.print(telemetry_tcp_bytes_sent);
        discovery_udp.print("|");
        discovery_udp.print(telemetry_count);
        discovery_udp.print("|");
        discovery_udp.print(telemetry_high_water);
        discovery_udp.print("|");
        discovery_udp.print(telemetry_bytes_dropped);
        discovery_udp.print("|");
        discovery_udp.print(STMSerial.available());
        discovery_udp.print("|");
        discovery_udp.print((uint32_t)stm_uart_rx_buffer_actual);
        discovery_udp.print("|");
        discovery_udp.print(stm_uart_fifo_config_result);
        discovery_udp.print("|");
        discovery_udp.print(stm_uart_timeout_config_result);
        discovery_udp.print("|");
        discovery_udp.print((uint32_t)telemetry_buffer_size);
        discovery_udp.print("|");
        discovery_udp.print((uint32_t)ESP.getFreeHeap());
        discovery_udp.print("|");
        discovery_udp.print((uint32_t)ESP.getMinFreeHeap());
        discovery_udp.print("|");
        discovery_udp.print((uint32_t)ESP.getMaxAllocHeap());
        discovery_udp.print("|");
        discovery_udp.print(telemetry_buffer_alloc_failures);
        discovery_udp.endPacket();

        return;
    }

    if (strcmp(buffer, DISCOVERY_REQUEST) != 0){
        return;
    }

    discovery_udp.beginPacket(discovery_udp.remoteIP(), discovery_udp.remotePort());

    discovery_udp.print(DISCOVERY_RESPONSE);

    discovery_udp.print("|");

    discovery_udp.print(TELEMETRY_PORT);

    discovery_udp.print("|");

    discovery_udp.print(COMMAND_PORT);

    discovery_udp.endPacket();
}

// TCP CLIENTS

static void accept_clients(){
    // TELEMETRY CLIENT

    WiFiClient new_telemetry_client = telemetry_server.accept();

    if (new_telemetry_client){
        if (!telemetry_client || !telemetry_client.connected()){
            telemetry_client.stop();

            // Discard buffered telemetry before starting a new session
            clear_telemetry_buffer();

            discard_waiting_stm_telemetry();

            telemetry_high_water = 0U;

            telemetry_client = new_telemetry_client;

            telemetry_client.setNoDelay(true);

            Serial.print("Telemetry client connected from ");

            Serial.println(telemetry_client.remoteIP());
        }

        else{
            new_telemetry_client.stop();
        }
    }

    // COMMAND CLIENT

    WiFiClient new_command_client = command_server.accept();

    if (new_command_client){
        if (!command_client || !command_client.connected()){
            command_client.stop();

            // Discard ACK/NAK from the previous connection
            clear_command_response_queue();

            command_client = new_command_client;

            command_client.setNoDelay(true);

            Serial.print("Command client connected from ");

            Serial.println(command_client.remoteIP());
        }

        else{
            new_command_client.stop();
        }
    }
}

// PC -> ESP -> STM COMMANDS

static void receive_pc_commands(){
    if (!command_client || !command_client.connected()){
        return;
    }

    uint8_t buffer[COMMAND_RX_BUDGET];

    size_t processed = 0U;

    while (command_client.available() && processed < COMMAND_RX_BUDGET){
        int available = command_client.available();

        if (available > (int)(COMMAND_RX_BUDGET - processed)){
            available = (int)(COMMAND_RX_BUDGET - processed);
        }

        if (available > (int)sizeof(buffer)){
            available = sizeof(buffer);
        }

        int received = command_client.read(buffer, available);

        if (received <= 0){
            break;
        }

        command_tcp_bytes_received += received;

        size_t sent = STMSerial.write(buffer, received);

        command_uart_bytes_sent += sent;

        processed += received;
    }
}

// COMMAND RESPONSE QUEUE

static void clear_command_response_queue(){
    command_response_head = 0U;
    command_response_tail = 0U;
    command_response_count = 0U;
}

static bool queue_command_response(uint8_t response){
    if (command_response_count >= COMMAND_RESPONSE_QUEUE_SIZE){
        command_response_dropped++;

        return false;
    }

    command_response_queue[command_response_head] = response;

    command_response_head++;

    if (command_response_head >= COMMAND_RESPONSE_QUEUE_SIZE){
        command_response_head = 0U;
    }

    command_response_count++;

    return true;
}

static void send_pending_command_responses(){
    if (command_response_count == 0U || !command_client || !command_client.connected()){
        return;
    }

    const int socket_fd = command_client.fd();

    if (socket_fd < 0){
        return;
    }

    // One non-blocking send of contiguous queued bytes
    size_t contiguous_length;

    if (command_response_head > command_response_tail){
        contiguous_length = command_response_head - command_response_tail;
    }
    else{
        contiguous_length = COMMAND_RESPONSE_QUEUE_SIZE - command_response_tail;
    }

    if (contiguous_length > command_response_count){
        contiguous_length = command_response_count;
    }

    int sent = ::send(socket_fd, &command_response_queue[command_response_tail], contiguous_length, MSG_DONTWAIT);

    if (sent > 0){
        command_response_tail += (size_t)sent;

        if (command_response_tail >= COMMAND_RESPONSE_QUEUE_SIZE){
            command_response_tail -= COMMAND_RESPONSE_QUEUE_SIZE;
        }

        command_response_count -= (size_t)sent;

        ack_tcp_bytes_sent += (uint32_t)sent;

        return;
    }

    if (sent == 0){
        return;
    }

    if (errno == EAGAIN || errno == EWOULDBLOCK){
        // Retry queued ACK/NAK when TCP has space
        return;
    }

    Serial.print("Command response TCP send error, errno=");

    Serial.println(errno);

    // Discard ACKs from the failed connection
    command_client.stop();
    clear_command_response_queue();
}

// STM ACK -> ESP -> PC

static void process_stm_ack(){
    if (!ack_pulse_ready){
        return;
    }

    // Copy ISR data atomically

    noInterrupts();

    uint32_t pulse_time_us = ack_pulse_time_us;

    ack_pulse_ready = false;

    interrupts();

    // Reject short pulses

    if (pulse_time_us < ACK_MIN_VALID_US){
        ack_invalid_count++;

        Serial.print("Invalid ACK pulse: ");

        Serial.print(pulse_time_us);

        Serial.println(" us");

        return;
    }

    uint8_t response;


    if (pulse_time_us < ACK_ACCEPTED_MAX_US){
        response = TCP_ACK_ACCEPTED;

        ack_accepted_count++;

        Serial.print("STM ACK: ACCEPTED, ");
    }


    else{
        response = TCP_ACK_REJECTED;

        ack_rejected_count++;

        Serial.print("STM ACK: REJECTED, ");
    }

    Serial.print(pulse_time_us);

    Serial.println(" us");

    // Queue ACK/NAK for TCP

    if (queue_command_response(response)){
        Serial.print("ACK queued for PC: 0x");

        Serial.println(response, HEX);
    }

    else{
        Serial.println("ERROR: command response queue full");
    }
}

// STM -> ESP TELEMETRY

static void receive_stm_data(){
    // Discard stale telemetry and reset the parser while disconnected
    if (!telemetry_client || !telemetry_client.connected()){
        discard_waiting_stm_telemetry();
        clear_telemetry_buffer();
        stm_tlm_parser_reset();
        return;
    }

    static uint8_t rx_chunk[STM_RX_CHUNK_SIZE];

    size_t processed = 0U;

    // Drain UART regardless of TCP queue occupancy; drop complete packets if full
    while (STMSerial.available() > 0 && processed < STM_RX_BUDGET){
        int available = STMSerial.available();

        if (available <= 0){
            break;
        }

        size_t remaining_budget = STM_RX_BUDGET - processed;

        size_t to_read = (size_t)available;

        if (to_read > STM_RX_CHUNK_SIZE){
            to_read = STM_RX_CHUNK_SIZE;
        }

        if (to_read > remaining_budget){
            to_read = remaining_budget;
        }

        size_t received = STMSerial.readBytes(rx_chunk, to_read);

        if (received == 0U){
            break;
        }

        last_stm_telemetry_byte_ms = millis();

        stm_telemetry_seen = true;

        stm_bytes_received += (uint32_t)received;

        processed += received;

        stm_tlm_feed(rx_chunk, received);
    }
}

static void check_stm_telemetry_loss(){
    if (!stm_telemetry_seen){
        return;
    }

    // Pending UART bytes indicate the STM link is still active
    if (STMSerial.available() > 0){
        last_stm_telemetry_byte_ms = millis();

        return;
    }

    uint32_t now = millis();

    if ((uint32_t)(now - last_stm_telemetry_byte_ms) < STM_TELEMETRY_LOSS_TIMEOUT_MS){
        return;
    }

    // Treat a telemetry timeout as a stream discontinuity

    stm_telemetry_seen = false;

    clear_telemetry_buffer();

    discard_waiting_stm_telemetry();

    // Reconnect the logger to reset its parser
    if (telemetry_client){
        telemetry_client.stop();
    }
}

// ESP -> PC TELEMETRY

static void send_telemetry_tcp(){
    if (!telemetry_client || !telemetry_client.connected()){
        return;
    }

    const int socket_fd = telemetry_client.fd();

    if (socket_fd < 0){
        return;
    }

    size_t budget = TELEMETRY_TX_BUDGET;

    // Use non-blocking send() instead of write() to avoid UART overflow
    while (telemetry_count > 0U && budget > 0U){
        size_t contiguous_length;

        if (telemetry_head > telemetry_tail){
            contiguous_length = telemetry_head - telemetry_tail;
        }

        else{
            contiguous_length = telemetry_buffer_size - telemetry_tail;
        }

        if (contiguous_length > telemetry_count){
            contiguous_length = telemetry_count;
        }

        if (contiguous_length > budget){
            contiguous_length = budget;
        }

        if (contiguous_length > TELEMETRY_TX_CHUNK_SIZE){
            contiguous_length = TELEMETRY_TX_CHUNK_SIZE;
        }

        int sent = ::send(socket_fd, &telemetry_buffer[telemetry_tail], contiguous_length, MSG_DONTWAIT);

        if (sent > 0){
            telemetry_tcp_bytes_sent += (uint32_t)sent;

            telemetry_tail += (size_t)sent;

            if (telemetry_tail >= telemetry_buffer_size){
                telemetry_tail -= telemetry_buffer_size;
            }

            telemetry_count -= (size_t)sent;

            budget -= (size_t)sent;

            continue;
        }

        if (sent == 0){
            return;
        }

        if (errno == EAGAIN || errno == EWOULDBLOCK){
            // TCP full; retry next loop
            return;
        }

        // Disconnect on other socket errors
        Serial.print("Telemetry TCP send error, errno=");

        Serial.println(errno);

        telemetry_client.stop();

        return;
    }
}

// CLEAN UP TCP CLIENTS

static void cleanup_clients(){
    if (telemetry_client && !telemetry_client.connected()){
        Serial.println("ESP: telemetry client disconnected");

        telemetry_client.stop();

        clear_telemetry_buffer();
    }

    if (command_client && !command_client.connected()){
        Serial.println("ESP: command client disconnected");

        command_client.stop();

        clear_command_response_queue();
    }
}

// DEBUG OUTPUT

static void print_debug(){
    return;
    uint32_t now = millis();

    if (now - last_debug_time < 1000U){
        return;
    }

    Serial.print("STM RX: ");

    Serial.print(stm_bytes_received);

    Serial.print(" B/s");

    Serial.print(" | TLM TCP TX: ");

    Serial.print(telemetry_tcp_bytes_sent);

    Serial.print(" B/s");

    Serial.print(" | CMD TCP RX: ");

    Serial.print(command_tcp_bytes_received);

    Serial.print(" B/s");

    Serial.print(" | CMD UART TX: ");

    Serial.print(command_uart_bytes_sent);

    Serial.print(" B/s");

    Serial.print(" | TLM buffer: ");

    Serial.print(telemetry_count);

    Serial.print(" | high water: ");

    Serial.print(telemetry_high_water);

    Serial.print(" | UART waiting: ");

    Serial.print(STMSerial.available());

    Serial.print(" | dropped: ");

    Serial.print(telemetry_bytes_dropped);

    Serial.print(" | pre-client discarded: ");

    Serial.print(telemetry_bytes_discarded_no_client);

    Serial.print(" | ACK: ");

    Serial.print(ack_accepted_count);

    Serial.print(" | NAK: ");

    Serial.print(ack_rejected_count);

    Serial.print(" | invalid: ");

    Serial.print(ack_invalid_count);

    Serial.print(" | CMD resp q: ");

    Serial.print(command_response_count);

    Serial.print(" | CMD resp dropped: ");

    Serial.print(command_response_dropped);

    Serial.print(" | ACK TCP TX: ");

    Serial.print(ack_tcp_bytes_sent);

    Serial.println(" B/s");

    // RESET PER-SECOND COUNTERS

    stm_bytes_received = 0U;

    telemetry_tcp_bytes_sent = 0U;

    command_tcp_bytes_received = 0U;

    command_uart_bytes_sent = 0U;

    ack_tcp_bytes_sent = 0U;

    last_debug_time = now;
}

// SETUP

void setup(){
    // USB SERIAL DEBUG

    Serial.begin(115200);

    delay(1000);

    Serial.println();

    Serial.println("================================");

    Serial.println("ESP BOOT / RESET");

    Serial.println("================================");

    // ACK STATE

    ack_rise_time_us = 0ULL;

    ack_pulse_time_us = 0U;

    ack_pulse_ready = false;

    clear_command_response_queue();

    // STM ACK GPIO

    pinMode(STM_ACK_PIN, INPUT_PULLDOWN);

    attachInterrupt(STM_ACK_PIN, ack_pin_isr, CHANGE);

    Serial.print("STM ACK input GPIO: ");

    Serial.println(STM_ACK_PIN);

    // WIFI

    WiFi.mode(WIFI_STA);

    WiFi.setSleep(false);

    WiFi.setAutoReconnect(true);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.print("Connecting to WiFi");

    while (WiFi.status() != WL_CONNECTED){
        delay(250);

        Serial.print(".");
    }

    Serial.println();

    Serial.println("WiFi connected");

    Serial.print("ESP IP: ");

    Serial.println(WiFi.localIP());

    // STM UART

    // Start UART after Wi-Fi connects to avoid stale telemetry buildup

    // Keep RX high while STM TX is high-impedance during reset
    pinMode(STM_RX_PIN, INPUT_PULLUP);

    stm_uart_rx_buffer_actual = STMSerial.setRxBufferSize(STM_UART_RX_BUFFER_SIZE);

    // Short timeout: read only available UART bytes
    STMSerial.setTimeout(1U);

    STMSerial.begin(STM_BAUD_RATE, SERIAL_8N1, STM_RX_PIN, STM_TX_PIN);

    // Lower RX FIFO threshold to tolerate ISR latency at 1 Mbaud
    stm_uart_fifo_config_result = (int32_t)uart_set_rx_full_threshold(UART_NUM_1, STM_RX_FIFO_THRESHOLD);

    stm_uart_timeout_config_result = (int32_t)uart_set_rx_timeout(UART_NUM_1, STM_RX_TIMEOUT_SYMBOLS);

    // Allocate the ring using heap remaining after Wi-Fi and UART setup
    allocate_telemetry_buffer();

    Serial.print("STM UART: ");

    Serial.print(STM_BAUD_RATE);

    Serial.println(" baud");

    Serial.print("STM UART RX buffer: ");

    Serial.print(STM_UART_RX_BUFFER_SIZE);

    Serial.println(" bytes");

    Serial.print("Telemetry ring buffer: ");

    Serial.print(telemetry_buffer_size);

    Serial.println(" bytes");

    // TCP SERVERS

    telemetry_server.begin();

    command_server.begin();

    // UDP DISCOVERY

    discovery_udp.begin(DISCOVERY_PORT);

    Serial.print("Telemetry port: ");

    Serial.println(TELEMETRY_PORT);

    Serial.print("Command port: ");

    Serial.println(COMMAND_PORT);

    Serial.print("Discovery port: ");

    Serial.println(DISCOVERY_PORT);

    Serial.println("ESP ready.");
}

// MAIN LOOP

void loop(){
    // Drain UART before Wi-Fi operations
    receive_stm_data();

    // WIFI DOWN

    if (WiFi.status() != WL_CONNECTED){
        print_debug();

        yield();

        return;
    }

    // DISCOVERY / NEW CLIENTS

    handle_discovery();

    accept_clients();

    // Prioritize commands and ACKs

    receive_pc_commands();

    process_stm_ack();

    send_pending_command_responses();

    // STM TELEMETRY

    receive_stm_data();

    // Service commands and ACKs again

    receive_pc_commands();

    process_stm_ack();

    send_pending_command_responses();

    // TELEMETRY TCP

    send_telemetry_tcp();

    // Drain UART immediately after TCP transmission
    receive_stm_data();

    // Final command/ACK service

    receive_pc_commands();

    process_stm_ack();

    send_pending_command_responses();

    // CONNECTION MAINTENANCE

    check_stm_telemetry_loss();

    cleanup_clients();

    // DEBUG

    print_debug();

    yield();
}
