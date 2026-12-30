#ifndef INC_SERVO_H_
#define INC_SERVO_H_

#include "main.h"
#include <stdint.h>

#define SERVO_PWM_MIN_US		500U
#define SERVO_PWM_CENTER_US		1500U
#define SERVO_PWM_MAX_US		2500U

#define SERVO_ANGLE_MIN_RAD		(-1.57079633f)
#define SERVO_ANGLE_MAX_RAD		(1.57079633f)

#define SERVO_ZERO_OFFSET_RAD (-0.785398f)	// -45 deg rotation due to the mounting part

/*
 * Mechanical tilt limits for the tricopter
 * +/-45 deg = +/-0.785398f rad
 */

#define SERVO_LIMIT_MIN_RAD		(-0.785398f)
#define SERVO_LIMIT_MAX_RAD		(0.785398f)

/*
 * Change to -1.0f if the servo moves in the opposite
 * direction relative to the model's positive tilt angle.
 */

#define SERVO_DIRECTION			-1.0f

void Servo_Init(void);

void Servo_SetPulse(uint16_t pulse_us);

void Servo_SetAngle(float angle_rad);

void Servo_Disable(void);

#endif
