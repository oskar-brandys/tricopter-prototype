#include "Command_Handler.h"

#include "actuator_commands.h"
#include "controller.h"
#include "estimator.h"
#include "servo.h"
#include "thrust_scaling.h"
#include "safety.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

// Helpers

static float read_f32_le(const uint8_t *data){	// using memcpy to convert bit stream to a float value
    uint32_t bits = ((uint32_t)data[0]) | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void disarm(TricopterArmState *arm_state){
    *arm_state = TRICOPTER_DISARMED;
    ActuatorCommands_Reset();
}

static bool open_loop_command_allowed(const TricopterMode *mode,
		const TricopterArmState *arm_state){
    if (*mode != TRICOPTER_MODE_OPEN_LOOP){
        return false;
    }
    if (*arm_state != TRICOPTER_ARMED){
        return false;
    }
    return true;
}

static bool handle_set_mode(const UART_RX_Frame_t *frame, TricopterMode *mode,
		TricopterArmState *arm_state){
    if (frame->payload_length != 1U){
        return false;
    }

    uint8_t requested_mode = frame->payload[0];

    if (requested_mode > TRICOPTER_MODE_CLOSED_LOOP_2){
        return false;
    }

    TricopterMode new_mode = (TricopterMode)requested_mode;
    *mode = new_mode;

    if (*mode == TRICOPTER_MODE_STANDBY){
            disarm(arm_state);
        }

    return true;
}

static bool handle_set_arm_state(const UART_RX_Frame_t *frame, const TricopterMode *mode, TricopterArmState *arm_state){
    if (frame->payload_length != 1U){
        return false;
    }

    uint8_t requested_state = frame->payload[0];

    if (requested_state > 1U){
        return false;
    }

    if (requested_state == 0U){
        disarm(arm_state);
        return true;
    }

    if (*mode == TRICOPTER_MODE_CLOSED_LOOP_1){
        if (!Controller_HasSetpoint() || !Estimator_AttitudeReady()){
            return false;
        }
    }

    if (*mode == TRICOPTER_MODE_STANDBY){
        return false;
    }

    Servo_Init();
    Safety_ClearLastReason();
    *arm_state = TRICOPTER_ARMED;
    return true;
}

static bool handle_open_loop_rotor(const UART_RX_Frame_t *frame, const TricopterMode *mode,
    const TricopterArmState *arm_state){

    if (frame->payload_length != 5U){
        return false;
    }

    if (!open_loop_command_allowed(mode, arm_state)){
        return false;
    }

    uint8_t rotor = frame->payload[0];

    if (rotor >= ACTUATOR_ROTOR_COUNT){
        return false;
    }

    float percent = read_f32_le(&frame->payload[1]);

    if (!isfinite(percent)){
        return false;
    }

    if (percent < 0.0f || percent > 100.0f){
        return false;
    }

    return ActuatorCommands_SetRotor(rotor, percent);
}

static bool handle_open_loop_servo(const UART_RX_Frame_t *frame, const TricopterMode *mode,
		const TricopterArmState *arm_state){

    if (frame->payload_length != 4U){
        return false;
    }

    if (!open_loop_command_allowed(mode, arm_state)){
        return false;
    }

    float angle_rad = read_f32_le(&frame->payload[0]);

    if (!isfinite(angle_rad)){
        return false;
    }

    return ActuatorCommands_SetServo(angle_rad);
}

static bool handle_open_loop_all(const UART_RX_Frame_t *frame, const TricopterMode *mode,
		const TricopterArmState *arm_state){

    if (frame->payload_length != 16U){
        return false;
    }

    if (!open_loop_command_allowed(mode, arm_state)){
        return false;
    }

    float rotor1 = read_f32_le(&frame->payload[0]);

    float rotor2 = read_f32_le(&frame->payload[4]);

    float rotor3 = read_f32_le(&frame->payload[8]);

    float servo = read_f32_le(&frame->payload[12]);

    if (!isfinite(rotor1) || !isfinite(rotor2) || !isfinite(rotor3) || !isfinite(servo)){
        return false;
    }


    if (rotor1 < 0.0f || rotor1 > 100.0f || rotor2 < 0.0f || rotor2 > 100.0f ||
    		rotor3 < 0.0f || rotor3 > 100.0f){
        return false;
    }

    return ActuatorCommands_SetAll(rotor1, rotor2, rotor3, servo);
}

static bool handle_closed_loop_1_setpoint(const UART_RX_Frame_t *frame,
		const TricopterMode *mode, const TricopterArmState *arm_state){
    if (frame->payload_length != 12U){
        return false;
    }

    float roll  = read_f32_le(&frame->payload[0]);
    float pitch = read_f32_le(&frame->payload[4]);
    float yaw   = read_f32_le(&frame->payload[8]);

    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)){
        return false;
    }

    return Controller_SetSetpoint(roll, pitch, yaw);
}

static bool handle_set_thrust_scale(const UART_RX_Frame_t *frame, const TricopterArmState *arm_state){
    if (frame->payload_length != 4U){
        return false;
    }
    if (*arm_state != TRICOPTER_DISARMED){
        return false;
    }
    const float scale =read_f32_le(&frame->payload[0]);
    return ThrustScaling_Set(scale);
}

// Header function

bool CommandHandler_HandleFrame(const UART_RX_Frame_t *frame, TricopterMode *mode,
		TricopterArmState *arm_state){
    if (frame == NULL || mode == NULL || arm_state == NULL){
        return false;
    }

    switch (frame->type){
        case UART_RX_MSG_SET_MODE:
            return handle_set_mode(frame, mode, arm_state);
        case UART_RX_MSG_SET_ARM_STATE:
            return handle_set_arm_state(frame, mode, arm_state);
        case UART_RX_MSG_OPEN_LOOP_ROTOR:
            return handle_open_loop_rotor(frame, mode, arm_state);
        case UART_RX_MSG_OPEN_LOOP_SERVO:
            return handle_open_loop_servo(frame, mode, arm_state);
        case UART_RX_MSG_OPEN_LOOP_ALL:
            return handle_open_loop_all(frame, mode, arm_state);
        case UART_RX_MSG_CLOSED_LOOP_1_SETPOINT:
			return handle_closed_loop_1_setpoint(frame, mode, arm_state);
        case UART_RX_MSG_SET_THRUST_SCALE:
            return handle_set_thrust_scale(frame,arm_state);

        default:
            return false;
    }
}
