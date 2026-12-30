#include "servo.h"

extern TIM_HandleTypeDef htim3;

void Servo_Init(void){
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    Servo_SetAngle(0.0f);
}


void Servo_SetPulse(uint16_t pulse_us){
    if (pulse_us < SERVO_PWM_MIN_US){
        pulse_us = SERVO_PWM_MIN_US;
    }
    else if (pulse_us > SERVO_PWM_MAX_US){
        pulse_us = SERVO_PWM_MAX_US;
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse_us);
}


void Servo_SetAngle(float angle_rad){

    if (angle_rad < SERVO_LIMIT_MIN_RAD){
        angle_rad = SERVO_LIMIT_MIN_RAD;
    }

    else if (angle_rad > SERVO_LIMIT_MAX_RAD){
        angle_rad = SERVO_LIMIT_MAX_RAD;
    }

    float servo_angle_rad = SERVO_ZERO_OFFSET_RAD + SERVO_DIRECTION * angle_rad;

	if (servo_angle_rad < SERVO_ANGLE_MIN_RAD){
		servo_angle_rad = SERVO_ANGLE_MIN_RAD;
	}
	else if (servo_angle_rad > SERVO_ANGLE_MAX_RAD){
		servo_angle_rad = SERVO_ANGLE_MAX_RAD;
	}

    float pulse = (float)SERVO_PWM_CENTER_US +  servo_angle_rad * (2000.0f / 3.14159265359f);

    Servo_SetPulse((uint16_t)pulse);
}

void Servo_Disable(void){
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
}
