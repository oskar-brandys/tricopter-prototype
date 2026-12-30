#include "actuator_commands.h"
#include "servo.h"
#include <math.h>

static ActuatorCommand_t commands;

// Helpers

static float clamp_percent(float percent){
    if (percent < 0.0f){
        return 0.0f;
    }
    if (percent > 100.0f){
        return 100.0f;
    }
    return percent;
}

static float clamp_servo_angle(float angle){
	if (angle < SERVO_LIMIT_MIN_RAD){
	        return SERVO_LIMIT_MIN_RAD;
	    }
	    if (angle > SERVO_LIMIT_MAX_RAD){
	        return SERVO_LIMIT_MAX_RAD;
	    }
	    return angle;
}

// Header functions

void ActuatorCommands_Init(void){
    ActuatorCommands_Reset();
    Servo_Init();
}

bool ActuatorCommands_SetRotor(uint8_t rotor, float percent){
    if (rotor >= ACTUATOR_ROTOR_COUNT){
        return false;
    }
    if (!isfinite(percent)){
        return false;
    }
    commands.rotor_percent[rotor] = clamp_percent(percent);
    return true;
}

bool ActuatorCommands_SetServo(float angle_rad){
    if (!isfinite(angle_rad)){
        return false;
    }
    commands.servo_angle_rad = clamp_servo_angle(angle_rad);
    return true;
}

bool ActuatorCommands_SetAll(float rotor1_percent, float rotor2_percent, float rotor3_percent,
		float servo_angle_rad){
    if (!isfinite(rotor1_percent) || !isfinite(rotor2_percent) ||
    		!isfinite(rotor3_percent) || !isfinite(servo_angle_rad)){
        return false;
    }
    commands.rotor_percent[0] = clamp_percent(rotor1_percent);
    commands.rotor_percent[1] = clamp_percent(rotor2_percent);
    commands.rotor_percent[2] = clamp_percent(rotor3_percent);
    commands.servo_angle_rad = clamp_servo_angle(servo_angle_rad);
    return true;
}

void ActuatorCommands_StopRotors(void){
    for (uint8_t i = 0U;i < ACTUATOR_ROTOR_COUNT;i++){
        commands.rotor_percent[i] = 0.0f;
    }
}

void ActuatorCommands_Reset(void){
    ActuatorCommands_StopRotors();
    Servo_Disable();
}

const ActuatorCommand_t *ActuatorCommands_Get(void){
    return &commands;
}
