#ifndef ACTUATOR_COMMANDS_H_
#define ACTUATOR_COMMANDS_H_

/*
 * A set of commands setting actuators' control variables. Also responsible for stopping servo's
 * timer resulting in it's halt of current draw. Disabling of rotors implemented by sending disarm
 * command. (However, to be checked if it actually results in current cutoff (there's chance they are
 * constantly armed and disarmed- check DShot documentation).
 */

#include <stdint.h>
#include <stdbool.h>

#define ACTUATOR_ROTOR_COUNT    3U

typedef struct{
    float rotor_percent[ACTUATOR_ROTOR_COUNT];
    float servo_angle_rad;
} ActuatorCommand_t;


void ActuatorCommands_Init(void);

bool ActuatorCommands_SetRotor(uint8_t rotor, float percent);

bool ActuatorCommands_SetServo(float angle_rad);

bool ActuatorCommands_SetAll(float rotor1_percent, float rotor2_percent, float rotor3_percent, float servo_angle_rad);

void ActuatorCommands_StopRotors(void);

void ActuatorCommands_Reset(void);

const ActuatorCommand_t *ActuatorCommands_Get(void);

#endif
