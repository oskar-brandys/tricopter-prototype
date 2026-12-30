#include "command_ack.h"

// Defined PWM widths for ACK and NACK
#define COMMAND_ACK_ACCEPTED_TIME_MS   20U
#define COMMAND_ACK_REJECTED_TIME_MS   80U

static bool ack_active = false;
static uint32_t ack_start_time = 0U;
static uint32_t ack_duration = 0U;

void CommandAck_Init(void){
    HAL_GPIO_WritePin(CMD_ACK_GPIO_Port, CMD_ACK_Pin, GPIO_PIN_RESET);
    ack_active = false;
    ack_start_time = 0U;
    ack_duration = 0U;
}

bool CommandAck_Send(CommandAckResult result){
    if (ack_active){
        return false;
    }
    switch (result){
        case COMMAND_ACK_ACCEPTED:
            ack_duration = COMMAND_ACK_ACCEPTED_TIME_MS;
            break;
        case COMMAND_ACK_REJECTED:
            ack_duration = COMMAND_ACK_REJECTED_TIME_MS;
            break;
        default:
            return false;
    }
    ack_start_time = HAL_GetTick();
    HAL_GPIO_WritePin(CMD_ACK_GPIO_Port, CMD_ACK_Pin, GPIO_PIN_SET);
    ack_active = true;
    return true;
}

void CommandAck_Process(void){
    if (!ack_active){
        return;
    }
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - ack_start_time) >= ack_duration){
        HAL_GPIO_WritePin(CMD_ACK_GPIO_Port, CMD_ACK_Pin, GPIO_PIN_RESET);
        ack_active = false;
    }
}

bool CommandAck_IsBusy(void){
    return ack_active;
}
