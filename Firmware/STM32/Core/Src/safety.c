#include "safety.h"

#include "actuator_commands.h"

#include <math.h>

static SafetyReason_t last_reason = SAFETY_REASON_NONE;

static bool previous_rate_valid = false;

static float previous_p = 0.0f;
static float previous_q = 0.0f;
static float previous_r = 0.0f;

static float alpha_p_filtered = 0.0f;
static float alpha_q_filtered = 0.0f;
static float alpha_r_filtered = 0.0f;

static float body_rate_magnitude = 0.0f;
static float angular_accel_magnitude = 0.0f;

static uint8_t body_rate_violation_count = 0U;
static uint8_t angular_accel_violation_count = 0U;
static uint8_t tilt_violation_count = 0U;

static uint32_t last_motion_update_ms = 0U;
static bool motion_update_seen = false;

static float vector_norm(float x, float y, float z){
    return sqrtf(x * x + y * y + z * z);
}

static bool safety_disarm(SafetyReason_t reason, TricopterArmState *arm_state){
    last_reason = reason;

    if (arm_state != NULL){
        *arm_state = TRICOPTER_DISARMED;
    }

    /*
     * Immediately clear stored actuator commands and
     * disable servo PWM, just like normal software disarm.
     */
    ActuatorCommands_Reset();

    body_rate_violation_count = 0U;
    angular_accel_violation_count = 0U;
    tilt_violation_count = 0U;

    return true;
}

void Safety_Init(void){
    last_reason = SAFETY_REASON_NONE;

    previous_rate_valid = false;

    previous_p = 0.0f;
    previous_q = 0.0f;
    previous_r = 0.0f;

    alpha_p_filtered = 0.0f;
    alpha_q_filtered = 0.0f;
    alpha_r_filtered = 0.0f;

    body_rate_magnitude = 0.0f;
    angular_accel_magnitude = 0.0f;

    body_rate_violation_count = 0U;
    angular_accel_violation_count = 0U;
    tilt_violation_count = 0U;

    last_motion_update_ms = 0U;
    motion_update_seen = false;
}

bool Safety_Update(const Estimator_State_t *state, bool armed, bool controller_active, float dt_s, uint32_t now_ms, TricopterArmState *arm_state){
    /*
     * Calling this function means fresh IMU motion data
     * has reached the estimator.
     */
    last_motion_update_ms = now_ms;
    motion_update_seen = true;

    if (state == NULL){
        if (armed){
            return safety_disarm(SAFETY_REASON_INVALID_STATE, arm_state);
        }

        return false;
    }

    /*
     * Non-finite estimator values are always unacceptable
     * while the vehicle is armed.
     */
    if (!isfinite(state->p) || !isfinite(state->q) || !isfinite(state->r) || !isfinite(state->roll) || !isfinite(state->pitch)){
        if (armed){
            return safety_disarm(SAFETY_REASON_INVALID_STATE, arm_state);
        }

        previous_rate_valid = false;
        return false;
    }

    /*
     * Keep the derivative initialized even while disarmed.
     *
     * This prevents a large artificial acceleration spike on
     * the first sample after ARM.
     */
    if (!previous_rate_valid){
        previous_p = state->p;
        previous_q = state->q;
        previous_r = state->r;

        previous_rate_valid = true;

        return false;
    }

    /*
     * Calculate measured body-rate magnitude.
     */
    body_rate_magnitude = vector_norm(state->p, state->q, state->r);

    /*
     * Calculate angular acceleration from the derivative
     * of the measured body rates.
     */
    if (isfinite(dt_s) && dt_s > 0.0f && dt_s <= 0.05f){
        const float alpha_p = (state->p - previous_p) / dt_s;

        const float alpha_q = (state->q - previous_q) / dt_s;

        const float alpha_r = (state->r - previous_r) / dt_s;

        const float beta = dt_s / (SAFETY_ANG_ACCEL_FILTER_TAU_S + dt_s);

        alpha_p_filtered += beta * (alpha_p - alpha_p_filtered);

        alpha_q_filtered += beta * (alpha_q - alpha_q_filtered);

        alpha_r_filtered += beta * (alpha_r - alpha_r_filtered);

        angular_accel_magnitude = vector_norm(alpha_p_filtered, alpha_q_filtered, alpha_r_filtered);
    }

    previous_p = state->p;
    previous_q = state->q;
    previous_r = state->r;

    /*
     * While disarmed, maintain estimator history but never
     * generate a safety trip.
     */
    if (!armed){
        body_rate_violation_count = 0U;
        angular_accel_violation_count = 0U;
        tilt_violation_count = 0U;

        return false;
    }

    /*
     * CLOSED_LOOP_1 requires a valid attitude estimate.
     *
     * OPEN_LOOP does not require this check because the
     * controller is not being used.
     */
    if (controller_active && !state->attitude_valid){
        return safety_disarm(SAFETY_REASON_ESTIMATOR_INVALID, arm_state);
    }

    // Body-rate limit

    if (body_rate_magnitude > SAFETY_MAX_BODY_RATE_RAD_S){
        if (body_rate_violation_count < SAFETY_TRIP_CONFIRM_SAMPLES){
            body_rate_violation_count++;
        }
    }
    else{
        body_rate_violation_count = 0U;
    }

    if (body_rate_violation_count >= SAFETY_TRIP_CONFIRM_SAMPLES){
        return safety_disarm(SAFETY_REASON_BODY_RATE, arm_state);
    }

     //Angular-acceleration limit

    if (angular_accel_magnitude > SAFETY_MAX_ANG_ACCEL_RAD_S2){
        if (angular_accel_violation_count < SAFETY_TRIP_CONFIRM_SAMPLES){
            angular_accel_violation_count++;
        }
    }
    else{
        angular_accel_violation_count = 0U;
    }

    if (angular_accel_violation_count >= SAFETY_TRIP_CONFIRM_SAMPLES){
        return safety_disarm(SAFETY_REASON_ANGULAR_ACCELERATION, arm_state);
    }

     // Extreme attitude

    const float body_z_projection = cosf(state->roll) * cosf(state->pitch);

    const float min_projection = cosf(SAFETY_MAX_TILT_RAD);

    if (body_z_projection < min_projection){
        if (tilt_violation_count < SAFETY_TRIP_CONFIRM_SAMPLES){
            tilt_violation_count++;
        }
    }
    else{
        tilt_violation_count = 0U;
    }

    if (tilt_violation_count >= SAFETY_TRIP_CONFIRM_SAMPLES){
        return safety_disarm(SAFETY_REASON_EXCESSIVE_TILT, arm_state);
    }

    return false;
}

bool Safety_CheckTimeout(uint32_t now_ms, bool armed, TricopterArmState *arm_state){
    if (!armed){
        return false;
    }

    /*
     * Normally the IMU is already updating before ARM,
     * so motion_update_seen should already be true.
     */
    if (!motion_update_seen){
        return false;
    }

    if ((uint32_t)(now_ms - last_motion_update_ms) > SAFETY_IMU_TIMEOUT_MS){
        return safety_disarm(SAFETY_REASON_IMU_TIMEOUT, arm_state);
    }

    return false;
}

SafetyReason_t Safety_GetLastReason(void){
    return last_reason;
}

void Safety_ClearLastReason(void){
    last_reason = SAFETY_REASON_NONE;
}

float Safety_GetBodyRateRadS(void){
    return body_rate_magnitude;
}

float Safety_GetAngularAccelerationRadS2(void){
    return angular_accel_magnitude;
}
