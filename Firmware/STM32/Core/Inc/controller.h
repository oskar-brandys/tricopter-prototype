#ifndef CONTROLLER_H
#define CONTROLLER_H

/*
 * Implementation of feed-forward geometric controller based on Euler angles. It supports two modes: position mode and attitude mode.
 * Attitude control error is evaluated geometrically on SO(3). In position mode, 3 linear coordinates and yaw angle setpoints are used as
 * setpoints, in attitude mode 3 angular coordinates are used as setpoints.
 */

#include <stdbool.h>
#include <stdint.h>

#include "estimator.h"
#include "thrust_scaling.h"

#define CONTROLLER_ROTOR_COUNT 3U

typedef struct
{
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
} Controller_Setpoint_t;

typedef struct
{
    float omega_rad_s;
    bool valid;
    uint32_t timestamp_ms;
} Controller_RotorFeedback_t;

typedef struct
{
    float rotor_percent[CONTROLLER_ROTOR_COUNT];
    float rotor_omega_cmd_rad_s[CONTROLLER_ROTOR_COUNT];
    float servo_angle_rad;

    float collective_body_z_N;
    float predicted_world_z_N;

    bool valid;
    bool saturated;
} Controller_Output_t;

void Controller_Init(void);

void Controller_SetArmed(bool armed);

bool Controller_SetSetpoint(float roll_rad, float pitch_rad, float yaw_rad);

void Controller_ClearSetpoint(void);

bool Controller_HasSetpoint(void);

const Controller_Setpoint_t *Controller_GetSetpoint(void);

void Controller_Update(const Estimator_State_t *state, const Controller_RotorFeedback_t feedback[CONTROLLER_ROTOR_COUNT], bool armed,
		float dt_s);

const Controller_Output_t *Controller_GetOutput(void);

#endif
