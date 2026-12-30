#ifndef SAFETY_H_
#define SAFETY_H_

#include "main.h"
#include "estimator.h"

#include <stdbool.h>
#include <stdint.h>


// SAFETY LIMITS

/*
 * Magnitude of body angular velocity:
 *
 * sqrt(p^2 + q^2 + r^2)
 *
 */
#define SAFETY_MAX_BODY_RATE_RAD_S          5*3.14f

#define SAFETY_MAX_ANG_ACCEL_RAD_S2         5*3.14f

// Time constant for angular acceleration obtained by differentiating gyro body rates

#define SAFETY_ANG_ACCEL_FILTER_TAU_S       0.050f

/*
 * Dynamic limits must be exceeded for several consecutive
 * motion samples before disarming.
 *
 * At ~416 Hz:
 * 3 samples ~= 7 ms.
 */

#define SAFETY_TRIP_CONFIRM_SAMPLES         3U

/*
 * Absolute attitude sanity limit.
 *
 * This is deliberately wider than your intended operating
 * range and is meant as a catastrophic-envelope limit
 */

#define SAFETY_MAX_TILT_RAD                 1.30899694f  //75 deg


// If fresh IMU motion data disappears while armed disarm the vehicle.

#define SAFETY_IMU_TIMEOUT_MS               100U


typedef enum
{
    SAFETY_REASON_NONE = 0,

    SAFETY_REASON_BODY_RATE,
    SAFETY_REASON_ANGULAR_ACCELERATION,
    SAFETY_REASON_EXCESSIVE_TILT,

    SAFETY_REASON_INVALID_STATE,
    SAFETY_REASON_ESTIMATOR_INVALID,
    SAFETY_REASON_IMU_TIMEOUT

} SafetyReason_t;


void Safety_Init(void);


bool Safety_Update(const Estimator_State_t *state, bool armed, bool controller_active,
		float dt_s, uint32_t now_ms, TricopterArmState *arm_state);


bool Safety_CheckTimeout(uint32_t now_ms, bool armed, TricopterArmState *arm_state);

SafetyReason_t Safety_GetLastReason(void);

void Safety_ClearLastReason(void);

float Safety_GetBodyRateRadS(void);
float Safety_GetAngularAccelerationRadS2(void);


#endif
