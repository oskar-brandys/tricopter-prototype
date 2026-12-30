#include "estimator.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define EST_PI                         3.14159265358979323846f
#define EST_TWO_PI                     (2.0f * EST_PI)
#define EST_G                          9.80665f

// Complementary-filter time constants
#define EST_ACC_ATT_TAU_S              0.45f
#define EST_MAG_YAW_TAU_S             5.0f
#define EST_MAG_TIMEOUT_S             0.20f
#define EST_MAG_MAX_YAW_ERROR_RAD     1.04719755f   /* 60 deg */
#define EST_BARO_POS_TAU_S             0.70f
#define EST_BARO_VEL_TAU_S             0.45f

// Accelerometer margins for use in attitude estimation
#define EST_ACC_NORM_MIN_G             0.75f
#define EST_ACC_NORM_MAX_G             1.25f

// Stationary gyro bias calibration
#define EST_GYRO_CAL_SAMPLES           500U
#define EST_GYRO_CAL_MAX_RATE_RAD_S    0.20f

// Baro measurement parameters
#define EST_BARO_REF_SAMPLES           32U
#define EST_BARO_DISARMED_REF_ALPHA    0.01f

// Magnetometer calibration parameters (to be filled)
#define EST_USE_MAG_YAW_CORRECTION     0
#define EST_MAG_BIAS_X_UT              0.0f
#define EST_MAG_BIAS_Y_UT              0.0f
#define EST_MAG_BIAS_Z_UT              0.0f
#define EST_MAG_SCALE_X                1.0f
#define EST_MAG_SCALE_Y                1.0f
#define EST_MAG_SCALE_Z                1.0f
#define EST_MAG_DECLINATION_RAD        0.0f
#define EST_MAG_YAW_OFFSET_RAD         0.0f

static Estimator_State_t state;
static bool estimator_armed = false;

static bool attitude_initialized = false;
static bool gyro_bias_ready = false;
static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;
static float gyro_bias_sum_x = 0.0f;
static float gyro_bias_sum_y = 0.0f;
static float gyro_bias_sum_z = 0.0f;
static uint32_t gyro_bias_samples = 0U;

static bool mag_has_measurement = false;
static bool mag_reference_ready = false;

static float latest_yaw_mag = 0.0f;
static float mag_yaw_reference_offset = 0.0f;
static float mag_sample_age_s = 1000.0f;

static bool baro_reference_ready = false;
static float baro_reference_pressure = 0.0f;
static float baro_reference_sum = 0.0f;
static uint32_t baro_reference_samples = 0U;
static bool baro_altitude_initialized = false;
static float previous_baro_altitude = 0.0f;
static float filtered_baro_velocity = 0.0f;

static float clampf_local(float x, float lo, float hi){
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float wrap_pi(float angle){
    while (angle > EST_PI) angle -= EST_TWO_PI;
    while (angle < -EST_PI) angle += EST_TWO_PI;
    return angle;
}

static float angle_error(float target, float value){
    return wrap_pi(target - value);
}

static float vector_norm(float x, float y, float z){
    return sqrtf(x*x + y*y + z*z);
}

static bool acceleration_is_gravity_like(const IMU_Vectors *a){
    float norm = vector_norm(a->x, a->y, a->z);
    float g_ratio = norm / EST_G;
    return (g_ratio >= EST_ACC_NORM_MIN_G) && (g_ratio <= EST_ACC_NORM_MAX_G);
}

static bool gyro_is_stationary(const IMU_Vectors *w){
    return vector_norm(w->x, w->y, w->z) <= EST_GYRO_CAL_MAX_RATE_RAD_S;
}

static void rotation_body_to_world(float roll, float pitch, float yaw, float R[3][3]){
    const float cr = cosf(roll);
    const float sr = sinf(roll);
    const float cp = cosf(pitch);
    const float sp = sinf(pitch);
    const float cy = cosf(yaw);
    const float sy = sinf(yaw);

    // R = Rz(yaw) * Ry(pitch) * Rx(roll), exactly as in the MATLAB model
    R[0][0] = cy * cp;
    R[0][1] = cy * sp * sr - sy * cr;
    R[0][2] = cy * sp * cr + sy * sr;

    R[1][0] = sy * cp;
    R[1][1] = sy * sp * sr + cy * cr;
    R[1][2] = sy * sp * cr - cy * sr;

    R[2][0] = -sp;
    R[2][1] = cp * sr;
    R[2][2] = cp * cr;
}

static void initialize_attitude_from_accel(const IMU_Vectors *a){
    const float horizontal = sqrtf(a->y*a->y + a->z*a->z);

    state.roll = atan2f(a->y, a->z);
    state.pitch = atan2f(-a->x, horizontal);
    state.yaw = 0.0f;

    attitude_initialized = true;
}

void Estimator_Init(void){
    memset(&state, 0, sizeof(state));

    estimator_armed = false;
    attitude_initialized = false;

    gyro_bias_ready = false;
    gyro_bias_x = 0.0f;
    gyro_bias_y = 0.0f;
    gyro_bias_z = 0.0f;
    gyro_bias_sum_x = 0.0f;
    gyro_bias_sum_y = 0.0f;
    gyro_bias_sum_z = 0.0f;
    gyro_bias_samples = 0U;

    mag_has_measurement = false;
    mag_reference_ready = false;

    latest_yaw_mag = 0.0f;
    mag_yaw_reference_offset = 0.0f;

    mag_sample_age_s = 1000.0f;

    baro_reference_ready = false;
    baro_reference_pressure = 0.0f;
    baro_reference_sum = 0.0f;
    baro_reference_samples = 0U;
    baro_altitude_initialized = false;
    previous_baro_altitude = 0.0f;
    filtered_baro_velocity = 0.0f;
}

void Estimator_SetArmed(bool armed){
    estimator_armed = armed;

    if (!armed){
        state.vx = 0.0f;
        state.vy = 0.0f;
        state.vz = 0.0f;
        state.x = 0.0f;
        state.y = 0.0f;
    }
}

void Estimator_UpdateMotion(const IMU_MotionData_t *motion, float dt_s){
    if (motion == NULL || !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.05f){
        return;
    }

    const IMU_Vectors *acc = &motion->acceleration;
    const IMU_Vectors *gyro = &motion->angular_rate;

    const bool gravity_like = acceleration_is_gravity_like(acc);
    const bool stationary_gyro = gyro_is_stationary(gyro);

    if (!attitude_initialized && gravity_like){
        initialize_attitude_from_accel(acc);
    }

    if (!gyro_bias_ready && !estimator_armed && gravity_like && stationary_gyro){
        gyro_bias_sum_x += gyro->x;
        gyro_bias_sum_y += gyro->y;
        gyro_bias_sum_z += gyro->z;
        gyro_bias_samples++;

        if (gyro_bias_samples >= EST_GYRO_CAL_SAMPLES){
            const float inv_n = 1.0f / (float)gyro_bias_samples;
            gyro_bias_x = gyro_bias_sum_x * inv_n;
            gyro_bias_y = gyro_bias_sum_y * inv_n;
            gyro_bias_z = gyro_bias_sum_z * inv_n;
            gyro_bias_ready = true;
        }
    }

    state.p = gyro->x - gyro_bias_x;
    state.q = gyro->y - gyro_bias_y;
    state.r = gyro->z - gyro_bias_z;

    if (attitude_initialized){
        const float sr = sinf(state.roll);
        const float cr = cosf(state.roll);
        const float cp_raw = cosf(state.pitch);
        const float cp = (fabsf(cp_raw) < 0.10f) ? copysignf(0.10f, cp_raw) : cp_raw;
        const float tp = sinf(state.pitch) / cp;

        // Body rates -> ZYX Euler rates
        const float roll_dot = state.p + state.q * sr * tp + state.r * cr * tp;
        const float pitch_dot = state.q * cr - state.r * sr;
        const float yaw_dot = (state.q * sr + state.r * cr) / cp;

        state.roll = wrap_pi(state.roll + roll_dot * dt_s);
        state.pitch += pitch_dot * dt_s;
        state.pitch = clampf_local(state.pitch, -1.553343f, 1.553343f); /* +/-89 deg */
        state.yaw = wrap_pi(state.yaw + yaw_dot * dt_s);

        if (gravity_like){
            const float roll_acc = atan2f(acc->y, acc->z);
            const float horizontal = sqrtf(acc->y*acc->y + acc->z*acc->z);
            const float pitch_acc = atan2f(-acc->x, horizontal);
            const float beta = dt_s / (EST_ACC_ATT_TAU_S + dt_s);

            state.roll = wrap_pi(state.roll + beta * angle_error(roll_acc, state.roll));
            state.pitch += beta * (pitch_acc - state.pitch);
        }

        mag_sample_age_s += dt_s;

        if (mag_sample_age_s > EST_MAG_TIMEOUT_S){
            state.mag_valid = false;
        }

#if EST_USE_MAG_YAW_CORRECTION
        if (mag_has_measurement && mag_reference_ready && state.mag_valid){
            const float mag_error = angle_error(latest_yaw_mag, state.yaw);

            /*
             * Ignore a wildly inconsistent compass measurement
             * instead of allowing it to drag the estimator around.
             */
            if (fabsf(mag_error) <= EST_MAG_MAX_YAW_ERROR_RAD){
                const float beta_yaw = dt_s / (EST_MAG_YAW_TAU_S + dt_s);

                state.yaw = wrap_pi(state.yaw + beta_yaw * mag_error);
            }
        }
#endif
        float R[3][3];
        rotation_body_to_world(state.roll, state.pitch, state.yaw, R);

        state.ax = R[0][0]*acc->x + R[0][1]*acc->y + R[0][2]*acc->z;
        state.ay = R[1][0]*acc->x + R[1][1]*acc->y + R[1][2]*acc->z;
        state.az = R[2][0]*acc->x + R[2][1]*acc->y + R[2][2]*acc->z - EST_G;

        if (estimator_armed){
            state.vx += state.ax * dt_s;
            state.vy += state.ay * dt_s;
            state.vz += state.az * dt_s;

            state.x += state.vx * dt_s;
            state.y += state.vy * dt_s;
            state.z += state.vz * dt_s;
        }
        else{
            state.vx = 0.0f;
            state.vy = 0.0f;
            state.vz = 0.0f;
            state.x = 0.0f;
            state.y = 0.0f;
            state.z = 0.0f;
        }
    }

    state.attitude_valid = attitude_initialized && gyro_bias_ready;
    state.position_valid = state.attitude_valid && baro_reference_ready;
}

void Estimator_UpdateMag(const IMU_Vectors *magnetic_field, float dt_s){
    (void)dt_s;

    /*
     * Wait until attitude and gyro bias are actually ready.
     *
     * This means the magnetic reference is aligned against
     * a meaningful gyro-based yaw estimate.
     */
    if (magnetic_field == NULL || !attitude_initialized || !gyro_bias_ready){
        return;
    }

    float mx = (magnetic_field->x - EST_MAG_BIAS_X_UT) * EST_MAG_SCALE_X;

    float my = (magnetic_field->y - EST_MAG_BIAS_Y_UT) * EST_MAG_SCALE_Y;

    float mz = (magnetic_field->z - EST_MAG_BIAS_Z_UT) * EST_MAG_SCALE_Z;

    if (!isfinite(mx) || !isfinite(my) || !isfinite(mz)){
        state.mag_valid = false;
        return;
    }

    const float mag_norm = vector_norm(mx, my, mz);

    if (!isfinite(mag_norm) || mag_norm < 1.0e-3f){
        state.mag_valid = false;
        return;
    }

    // Tilt compensation

    const float sr = sinf(state.roll);
    const float cr = cosf(state.roll);

    const float sp = sinf(state.pitch);
    const float cp = cosf(state.pitch);

    const float mx_h = mx * cp + my * sr * sp + mz * cr * sp;

    const float my_h = my * cr - mz * sr;

    const float yaw_mag_absolute = wrap_pi(atan2f(-my_h, mx_h) + EST_MAG_DECLINATION_RAD + EST_MAG_YAW_OFFSET_RAD);

    /*
     * Capture magnetic reference ONCE.
     *
     * Do this only while disarmed.
     *
     * Instead of forcing estimator yaw to magnetic north,
     * calculate an offset which makes magnetic yaw equal to
     * the CURRENT estimator yaw:
     *
     * yaw_mag_absolute + offset = state.yaw
     */

    if (!mag_reference_ready){
        if (estimator_armed){
            return;
        }

        mag_yaw_reference_offset = wrap_pi(state.yaw - yaw_mag_absolute);

        mag_reference_ready = true;
    }

    latest_yaw_mag = wrap_pi(yaw_mag_absolute + mag_yaw_reference_offset);

    mag_has_measurement = true;
    mag_sample_age_s = 0.0f;

    state.mag_valid = true;
}

void Estimator_UpdateBaro(const IMU_BaroData_t *barometer, float dt_s){
    if (barometer == NULL || !isfinite(barometer->pressure) || barometer->pressure <= 1.0f){
        return;
    }

    const float pressure = barometer->pressure;

    if (!baro_reference_ready){
        if (!estimator_armed){
            baro_reference_sum += pressure;
            baro_reference_samples++;

            if (baro_reference_samples >= EST_BARO_REF_SAMPLES){
                baro_reference_pressure = baro_reference_sum / (float)baro_reference_samples;
                baro_reference_ready = true;
                state.baro_valid = true;
            }
        }
        return;
    }

    /* While disarmed, slowly make the current test-stand height the z=0
     * reference. CLOSED_LOOP_1 does not use z, but this gives sensible logs.
     */
    if (!estimator_armed){
        baro_reference_pressure += EST_BARO_DISARMED_REF_ALPHA * (pressure - baro_reference_pressure);
        state.z = 0.0f;
        state.vz = 0.0f;
        baro_altitude_initialized = false;
        state.baro_valid = true;
        return;
    }

    if (!isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.5f){
        return;
    }

    /* Relative altitude from the standard-atmosphere barometric formula.
     * Pressure units cancel in the ratio, so hPa from the LPS22DF is fine.
     */
    const float ratio = pressure / baro_reference_pressure;
    const float altitude = 44330.0f * (1.0f - powf(ratio, 0.19029495f));

    if (!baro_altitude_initialized){
        previous_baro_altitude = altitude;
        baro_altitude_initialized = true;
        state.z = altitude;
        filtered_baro_velocity = 0.0f;
    }
    else{
        const float raw_baro_velocity = (altitude - previous_baro_altitude) / dt_s;
        previous_baro_altitude = altitude;

        const float beta_v = dt_s / (EST_BARO_VEL_TAU_S + dt_s);
        filtered_baro_velocity += beta_v * (raw_baro_velocity - filtered_baro_velocity);

        const float beta_z = dt_s / (EST_BARO_POS_TAU_S + dt_s);
        state.z += beta_z * (altitude - state.z);
        state.vz += beta_v * (filtered_baro_velocity - state.vz);
    }

    state.baro_valid = true;
    state.position_valid = state.attitude_valid;
}

const Estimator_State_t *Estimator_GetState(void){
    return &state;
}

bool Estimator_AttitudeReady(void){
    return state.attitude_valid;
}

bool Estimator_FullStateReady(void){
    return state.attitude_valid && state.mag_valid && state.baro_valid;
}

void Estimator_ResetPosition(void){
    state.x = 0.0f;
    state.y = 0.0f;
    state.z = 0.0f;
    state.vx = 0.0f;
    state.vy = 0.0f;
    state.vz = 0.0f;
    state.ax = 0.0f;
    state.ay = 0.0f;
    state.az = 0.0f;
    baro_altitude_initialized = false;
}
