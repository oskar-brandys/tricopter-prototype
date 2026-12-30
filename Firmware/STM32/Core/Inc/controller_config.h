#ifndef CONTROLLER_CONFIG_H
#define CONTROLLER_CONFIG_H

/*
 * Definition of physical properties of an object and of controller parameters.
 */

// MODEL PARAMETERS

// Gravity
#define CONTROLLER_GRAVITY_M_S2            9.80665f
// Mass
#define CONTROLLER_MASS_KG                  1.959f
// Arm length
#define CONTROLLER_ARM_LENGTH_M             0.400f
// Rotor static characteristic
#define CONTROLLER_KF_N_PER_RAD2            1.553909e-05f
#define CONTROLLER_KM_NM_PER_RAD2           2.981206e-07f
// Rotor spin direction: +1 (clockwise) / -1 (counter-clockwise)
#define CONTROLLER_S1                       1.0f
#define CONTROLLER_S2                      -1.0f
#define CONTROLLER_S3                       1.0f
// Moments of inertia
#define CONTROLLER_IXX_KGM2                 0.043270905f
#define CONTROLLER_IYY_KGM2                 0.057285173f
#define CONTROLLER_IZZ_KGM2                 0.099123053f
// Rotor dynamic characteristic (gain and w = f(u) coefficients)
#define CONTROLLER_K_ROTOR                  1.000176f
#define CONTROLLER_K_SERVO                  1.010856f
#define CONTROLLER_ROTOR_MAP_A              28.006084056518347f
#define CONTROLLER_ROTOR_MAP_B              -0.347944866444300f
#define CONTROLLER_ROTOR_MAP_C              0.003003844716821f
// Rotor control signal saturation
#define CONTROLLER_ROTOR_U_MIN_PCT          0.0f
#define CONTROLLER_ROTOR_U_MAX_PCT          50.0f
// Max rotor speed limited by assumption and identification range
#define CONTROLLER_MAX_OMEGA_RAD_S (CONTROLLER_K_ROTOR * ( \
        CONTROLLER_ROTOR_MAP_A * CONTROLLER_ROTOR_U_MAX_PCT + \
        CONTROLLER_ROTOR_MAP_B * CONTROLLER_ROTOR_U_MAX_PCT * CONTROLLER_ROTOR_U_MAX_PCT + \
        CONTROLLER_ROTOR_MAP_C * CONTROLLER_ROTOR_U_MAX_PCT * CONTROLLER_ROTOR_U_MAX_PCT * CONTROLLER_ROTOR_U_MAX_PCT))

// CONTROLLER PARAMETERS
// PD terms
#define CONTROLLER_KP_ROLL                  0.80f
#define CONTROLLER_KP_PITCH                 0.80f
#define CONTROLLER_KP_YAW                   0.60f
#define CONTROLLER_KD_ROLL                  0.70f
#define CONTROLLER_KD_PITCH                 0.70f
#define CONTROLLER_KD_YAW                   0.50f

// Moment saturation
#define CONTROLLER_MAX_MX_NM                0.30f
#define CONTROLLER_MAX_MY_NM                0.40f
#define CONTROLLER_MAX_MZ_NM                0.60f

// Vertical projection guard (for angle control)
#define CONTROLLER_MIN_VERTICAL_PROJECTION  0.50f
// Tilt limit
#define CONTROLLER_MAX_SETPOINT_TILT_RAD    0.785398163f  // 55 deg
// Servo angle limit (defined by construction)
#define CONTROLLER_MAX_SERVO_RAD            0.785398163f  // 45 deg

// Rotor controller parameters
#define CONTROLLER_SPEED_KP_PCT_PER_RAD_S   0.030f
#define CONTROLLER_SPEED_KI_PCT_PER_RAD     0.120f
#define CONTROLLER_SPEED_I_LIMIT_PCT        25.0f

// Throttle ramping speed (u/s)
#define CONTROLLER_THROTTLE_SLEW_PCT_S      50.0f

#endif
