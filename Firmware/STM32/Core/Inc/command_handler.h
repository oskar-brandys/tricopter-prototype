#ifndef COMMAND_HANDLER_H_
#define COMMAND_HANDLER_H_

/*
 * Function responsible for receiving and interpreting commands from PC received over UART from ESP.
 */

#include "main.h"
#include "UART_RX.h"
#include <stdbool.h>

bool CommandHandler_HandleFrame(const UART_RX_Frame_t *frame, TricopterMode *mode, TricopterArmState *arm_state);

#endif
