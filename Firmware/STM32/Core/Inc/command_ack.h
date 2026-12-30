#ifndef COMMAND_ACK_H_
#define COMMAND_ACK_H_

/*
 * Acknowledged signal sending. Each PC command expects ACK or NACK signal in response. It's send on
 * separate connection to ESP via PWM (20ms pulse for accepted command and 80ms for rejected command).
 */

#include "main.h"
#include <stdbool.h>

typedef enum{
    COMMAND_ACK_ACCEPTED = 0U,
    COMMAND_ACK_REJECTED

} CommandAckResult;

void CommandAck_Init(void);

bool CommandAck_Send(CommandAckResult result);

void CommandAck_Process(void);

bool CommandAck_IsBusy(void);

#endif
