#ifndef DSHOT_H_
#define DSHOT_H_

/*
 * 	ESC uses DShot protocol (https://betaflight.com/docs/development/API/Dshot) for throttle control. It's a PWM protocol, where length
 * 	of raised edge during one bit signifies if bit is 1 or 0. The length is defined by chosen protocol version (in this case DShot600 is
 * 	used, guaranteeing 600kbit/s transmission speed. DShot_ReleaseBootloader was added in order to exit ESC bootloader mode after STM
 * 	restart.
 */

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

#define DSHOT_MIN_THROTTLE		48U		// first 47 bits reserved for commands

#define DSHOT_MAX_THROTTLE		2047U	// MAX_THROTTLE to be possibly changed, max throttle physically limited by ESC max current

#define DSHOT_ROTOR_COUNT		3

typedef enum{

	DSHOT_ROTOR_NONE = -1,
	DSHOT_ROTOR_1 = 0,
	DSHOT_ROTOR_2 = 1,
	DSHOT_ROTOR_3 = 2

}	DShot_Rotor_t;

void DShot_Init(void);

bool DShot_Send(uint16_t throttle[DSHOT_ROTOR_COUNT], DShot_Rotor_t telemetry_rotor);

void DShot_TransmissionComplete(void);

void DShot_ReleaseBootloader(void);

#endif
