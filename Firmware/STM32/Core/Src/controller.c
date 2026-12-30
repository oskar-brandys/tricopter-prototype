#include "controller.h"
#include "controller_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define CTRL_PI       3.14159265358979323846f
#define CTRL_TWO_PI   (2.0f * CTRL_PI)
#define CTRL_SQRT3    1.7320508075688772935f

static Controller_Setpoint_t setpoint;
static bool setpoint_valid = false;
static Controller_Output_t output;
static bool controller_armed = false;

static float speed_integrator[CONTROLLER_ROTOR_COUNT];
static float previous_percent[CONTROLLER_ROTOR_COUNT];
static uint32_t last_feedback_timestamp[CONTROLLER_ROTOR_COUNT];

static float clampf_local(float x, float lo, float hi){
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float wrap_pi(float angle){
    while (angle > CTRL_PI) angle -= CTRL_TWO_PI;
    while (angle < -CTRL_PI) angle += CTRL_TWO_PI;
    return angle;
}

static void rotation_body_to_world(float roll, float pitch, float yaw, float R[3][3]){
    const float cr = cosf(roll);
    const float sr = sinf(roll);
    const float cp = cosf(pitch);
    const float sp = sinf(pitch);
    const float cy = cosf(yaw);
    const float sy = sinf(yaw);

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

static void geometric_attitude_error(const float Rd[3][3], const float R[3][3], float e_R[3]){
    // E = Rd^T * R
    // SO = (Rd.'*R - R.'*Rd)/2 = (E-E^T)/2.

    float E[3][3] = {{0}};

    for (uint8_t i = 0U; i < 3U; i++){
        for (uint8_t j = 0U; j < 3U; j++){
            for (uint8_t k = 0U; k < 3U; k++){
                E[i][j] += Rd[k][i] * R[k][j];
            }
        }
    }

    e_R[0] = 0.5f * (E[2][1] - E[1][2]);
    e_R[1] = 0.5f * (E[0][2] - E[2][0]);
    e_R[2] = 0.5f * (E[1][0] - E[0][1]);
}

typedef struct{
    float f1;
    float f2;
    float f3;
    float gamma;
    bool saturated;
} MixerResult_t;

static MixerResult_t tricopter_mixer(float F_cmd, const float M_cmd[3]){
    MixerResult_t result = {0};
    const float L = CONTROLLER_ARM_LENGTH_M;
    const float kf = CONTROLLER_KF_N_PER_RAD2;
    const float km_over_kf = CONTROLLER_KM_NM_PER_RAD2 / CONTROLLER_KF_N_PER_RAD2;

    // Fz = f1 + f2 + f3*cos(gamma)
    // Mx = sqrt(3)/2 * L * (f1 - f2)
    // My = L*f3*cos(gamma) - L/2*(f1 + f2) - s3*(km/kf)*f3*sin(gamma)
    // Mz = L*f3*sin(gamma) + (km/kf) * (s1*f1 + s2*f2 + s3*f3*cos(gamma))

    const float front_force_difference = 2.0f * M_cmd[0] / (CTRL_SQRT3 * L);
    float f3_est = fmaxf(F_cmd / 3.0f, 0.05f * CONTROLLER_MASS_KG * CONTROLLER_GRAVITY_M_S2);
    float gamma = 0.0f;
    float f3 = f3_est;

    for (uint8_t iteration = 0U; iteration < 3U; iteration++){
        const float c_est = cosf(gamma);
        const float front_force_sum = F_cmd - f3_est * c_est;
        const float front_yaw_drag = km_over_kf * 0.5f * ((CONTROLLER_S1 + CONTROLLER_S2) * front_force_sum + (CONTROLLER_S1 - CONTROLLER_S2) * front_force_difference);
        const float tail_yaw_required = M_cmd[2] - front_yaw_drag;
        const float A = f3_est * L;
        const float B = f3_est * CONTROLLER_S3 * km_over_kf;
        const float yaw_authority = sqrtf(A * A + B * B);

        if (yaw_authority > 1.0e-6f){
            const float asin_arg = clampf_local(tail_yaw_required / yaw_authority, -1.0f, 1.0f);
            gamma = asinf(asin_arg) - atan2f(B, A);
        }
        else{
            gamma = -atan2f(CONTROLLER_S3 * km_over_kf, L);
        }

        const float unclamped_gamma = gamma;
        gamma = clampf_local(gamma, -CONTROLLER_MAX_SERVO_RAD, CONTROLLER_MAX_SERVO_RAD);

        if (gamma != unclamped_gamma){
            result.saturated = true;
        }

        const float c = cosf(gamma);
        const float s = sinf(gamma);

        const float denominator = 1.5f * L * c - CONTROLLER_S3 * km_over_kf * s;

        if (fabsf(denominator) < 1.0e-6f){
            result.saturated = true;
            return result;
        }

        f3 = (M_cmd[1] + 0.5f * L * F_cmd) / denominator;
        f3_est = fmaxf(f3, 0.001f);
    }

    result.gamma = gamma;
    result.f3 = f3;
    const float c = cosf(result.gamma);

    result.f2 = (F_cmd - result.f3 * c - front_force_difference) / 2.0f;
    result.f1 = F_cmd - result.f3 * c - result.f2;

    const float f_max = kf * CONTROLLER_MAX_OMEGA_RAD_S * CONTROLLER_MAX_OMEGA_RAD_S;
    const float f1_unclamped = result.f1;
    const float f2_unclamped = result.f2;
    const float f3_unclamped = result.f3;

    result.f1 = clampf_local(result.f1, 0.0f, f_max);
    result.f2 = clampf_local(result.f2, 0.0f, f_max);
    result.f3 = clampf_local(result.f3, 0.0f, f_max);

    if (result.f1 != f1_unclamped || result.f2 != f2_unclamped || result.f3 != f3_unclamped){
        result.saturated = true;
    }

    return result;
}

static float predicted_world_z_force(const float R[3][3], const MixerResult_t *mix){
    const float Fy_B = -mix->f3 * sinf(mix->gamma);

    const float Fz_B = mix->f1 + mix->f2 + mix->f3 * cosf(mix->gamma);

    return R[2][1] * Fy_B + R[2][2] * Fz_B;
}

static float rotor_steady_omega_from_percent(float percent){
    const float u = clampf_local(percent, CONTROLLER_ROTOR_U_MIN_PCT, CONTROLLER_ROTOR_U_MAX_PCT);

    const float omega_target = CONTROLLER_ROTOR_MAP_A * u + CONTROLLER_ROTOR_MAP_B * u * u + CONTROLLER_ROTOR_MAP_C * u * u * u;

    return CONTROLLER_K_ROTOR * omega_target;
}

static float rotor_feedforward_percent(float omega_cmd){
    if (!isfinite(omega_cmd) || omega_cmd <= 0.0f){
        return CONTROLLER_ROTOR_U_MIN_PCT;
    }

    const float omega_max = rotor_steady_omega_from_percent(CONTROLLER_ROTOR_U_MAX_PCT);

    if (omega_cmd >= omega_max){
        return CONTROLLER_ROTOR_U_MAX_PCT;
    }
    // Bisection used for simplicity

    float lo = CONTROLLER_ROTOR_U_MIN_PCT;
    float hi = CONTROLLER_ROTOR_U_MAX_PCT;

    for (uint8_t iteration = 0U; iteration < 24U; iteration++){
        const float mid = 0.5f * (lo + hi);
        const float omega_mid = rotor_steady_omega_from_percent(mid);

        if (omega_mid < omega_cmd){
            lo = mid;
        }
        else{
            hi = mid;
        }
    }
    return 0.5f * (lo + hi);
}

static float rotor_speed_controller(uint8_t rotor, float omega_cmd, const Controller_RotorFeedback_t *feedback, float dt_outer){
    const float ff_percent = rotor_feedforward_percent(omega_cmd);

    float correction = speed_integrator[rotor];

    if (feedback != NULL && feedback->valid && isfinite(feedback->omega_rad_s)){
        const float error = omega_cmd - feedback->omega_rad_s;

        float feedback_dt = dt_outer;
        if (feedback->timestamp_ms != last_feedback_timestamp[rotor]){
            if (last_feedback_timestamp[rotor] != 0U){
                const uint32_t delta_ms = feedback->timestamp_ms - last_feedback_timestamp[rotor];
                feedback_dt = 0.001f * (float)delta_ms;
            }

            if (feedback_dt <= 0.0f || feedback_dt > 0.10f){
                feedback_dt = 0.006f;
            }

            speed_integrator[rotor] += CONTROLLER_SPEED_KI_PCT_PER_RAD * error * feedback_dt;
            speed_integrator[rotor] = clampf_local(speed_integrator[rotor], -CONTROLLER_SPEED_I_LIMIT_PCT, CONTROLLER_SPEED_I_LIMIT_PCT);
            last_feedback_timestamp[rotor] = feedback->timestamp_ms;
        }

        correction = CONTROLLER_SPEED_KP_PCT_PER_RAD_S * error + speed_integrator[rotor];
    }

    float target_percent = clampf_local(ff_percent + correction, CONTROLLER_ROTOR_U_MIN_PCT, CONTROLLER_ROTOR_U_MAX_PCT);

    const float max_step = CONTROLLER_THROTTLE_SLEW_PCT_S * dt_outer;
    const float delta = clampf_local(target_percent - previous_percent[rotor], -max_step, max_step);

    previous_percent[rotor] += delta;
    previous_percent[rotor] = clampf_local(previous_percent[rotor], CONTROLLER_ROTOR_U_MIN_PCT, CONTROLLER_ROTOR_U_MAX_PCT);
    return previous_percent[rotor];
}

static void reset_dynamic_state(void){
    memset(speed_integrator, 0, sizeof(speed_integrator));
    memset(previous_percent, 0, sizeof(previous_percent));
    memset(last_feedback_timestamp, 0, sizeof(last_feedback_timestamp));
    memset(&output, 0, sizeof(output));
}

void Controller_Init(void){
    memset(&setpoint, 0, sizeof(setpoint));
    setpoint_valid = false;
    controller_armed = false;
    reset_dynamic_state();
}

void Controller_SetArmed(bool armed){
    if (armed != controller_armed){
        controller_armed = armed;
        reset_dynamic_state();
    }
}

bool Controller_SetSetpoint(float roll_rad, float pitch_rad, float yaw_rad){
    if (!isfinite(roll_rad) || !isfinite(pitch_rad) || !isfinite(yaw_rad)){
        return false;
    }
    if (fabsf(roll_rad) > CONTROLLER_MAX_SETPOINT_TILT_RAD || fabsf(pitch_rad) > CONTROLLER_MAX_SETPOINT_TILT_RAD){
        return false;
    }

    const float projection = cosf(roll_rad) * cosf(pitch_rad);
    if (projection < CONTROLLER_MIN_VERTICAL_PROJECTION){
        return false;
    }

    setpoint.roll_rad = roll_rad;
    setpoint.pitch_rad = pitch_rad;
    setpoint.yaw_rad = wrap_pi(yaw_rad);
    setpoint_valid = true;
    return true;
}

void Controller_ClearSetpoint(void){
    setpoint_valid = false;
    memset(&setpoint, 0, sizeof(setpoint));
    reset_dynamic_state();
}

bool Controller_HasSetpoint(void){
    return setpoint_valid;
}

const Controller_Setpoint_t *Controller_GetSetpoint(void){
    return &setpoint;
}

void Controller_Update(const Estimator_State_t *s, const Controller_RotorFeedback_t feedback[CONTROLLER_ROTOR_COUNT], bool armed, float dt_s){
    if (s == NULL || !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.05f){
        return;
    }

    Controller_SetArmed(armed);

    if (!armed || !setpoint_valid || !s->attitude_valid){
        // Never expose stale actuator commands when the controller is inactive
        memset(&output, 0, sizeof(output));
        return;
    }

    if (!isfinite(s->roll) || !isfinite(s->pitch) || !isfinite(s->yaw) || !isfinite(s->p) || !isfinite(s->q) || !isfinite(s->r)){
        memset(&output, 0, sizeof(output));
        return;
    }

    float R[3][3];
    float Rd[3][3];
    rotation_body_to_world(s->roll, s->pitch, s->yaw, R);
    rotation_body_to_world(setpoint.roll_rad, setpoint.pitch_rad, setpoint.yaw_rad, Rd);

    const float vertical_projection = R[2][2];
    if (vertical_projection < CONTROLLER_MIN_VERTICAL_PROJECTION){
        memset(&output, 0, sizeof(output));
        output.valid = false;
        output.saturated = true;
        return;
    }

    float e_R[3];
    geometric_attitude_error(Rd, R, e_R);

    const float p = s->p;
    const float q = s->q;
    const float r = s->r;

    // cross(w, I*w), diagonal inertia tensor
    const float gyro_x = (CONTROLLER_IZZ_KGM2 - CONTROLLER_IYY_KGM2) * q * r;
    const float gyro_y = (CONTROLLER_IXX_KGM2 - CONTROLLER_IZZ_KGM2) * r * p;
    const float gyro_z = (CONTROLLER_IYY_KGM2 - CONTROLLER_IXX_KGM2) * p * q;

    const float yaw_error = wrap_pi(s->yaw - setpoint.yaw_rad);

    float M_cmd[3];
    M_cmd[0] = -CONTROLLER_KP_ROLL  * e_R[0] - CONTROLLER_KD_ROLL  * p + gyro_x;
    M_cmd[1] = -CONTROLLER_KP_PITCH * e_R[1] - CONTROLLER_KD_PITCH * q + gyro_y;
    M_cmd[2] = -CONTROLLER_KP_YAW   * yaw_error - CONTROLLER_KD_YAW * r + gyro_z;

    M_cmd[0] = clampf_local(M_cmd[0], -CONTROLLER_MAX_MX_NM, CONTROLLER_MAX_MX_NM);
    M_cmd[1] = clampf_local(M_cmd[1], -CONTROLLER_MAX_MY_NM, CONTROLLER_MAX_MY_NM);
    M_cmd[2] = clampf_local(M_cmd[2], -CONTROLLER_MAX_MZ_NM, CONTROLLER_MAX_MZ_NM);

    const float weight = CONTROLLER_MASS_KG * CONTROLLER_GRAVITY_M_S2;

    float F_cmd = weight / vertical_projection;
    const float max_total_body_z = 3.0f * CONTROLLER_KF_N_PER_RAD2 * CONTROLLER_MAX_OMEGA_RAD_S * CONTROLLER_MAX_OMEGA_RAD_S;
    F_cmd = clampf_local(F_cmd, 0.0f, max_total_body_z);

    MixerResult_t mix = {0};
    float predicted_fz = 0.0f;

    for (uint8_t iteration = 0U; iteration < 3U; iteration++){
        mix = tricopter_mixer(F_cmd, M_cmd);
        predicted_fz = predicted_world_z_force(R, &mix);
        const float correction = (weight - predicted_fz) / vertical_projection;
        F_cmd = clampf_local(F_cmd + correction, 0.0f, max_total_body_z);
    }

    mix = tricopter_mixer(F_cmd, M_cmd);
    predicted_fz = predicted_world_z_force(R, &mix);

    float rotor_thrust_N[CONTROLLER_ROTOR_COUNT] = {mix.f1, mix.f2, mix.f3};

    const float thrust_scale = ThrustScaling_Get();
    apply_rotor_thrust_scale(rotor_thrust_N, thrust_scale);

    const float omega_cmd[3] = {sqrtf(rotor_thrust_N[0] / CONTROLLER_KF_N_PER_RAD2), sqrtf(rotor_thrust_N[1] / CONTROLLER_KF_N_PER_RAD2), sqrtf(rotor_thrust_N[2] / CONTROLLER_KF_N_PER_RAD2)};

    output.saturated = mix.saturated;
    output.collective_body_z_N = F_cmd * thrust_scale;
    output.predicted_world_z_N = predicted_fz * thrust_scale;
    output.servo_angle_rad = mix.gamma / CONTROLLER_K_SERVO;

    for (uint8_t i = 0U; i < CONTROLLER_ROTOR_COUNT; i++){
        output.rotor_omega_cmd_rad_s[i] = omega_cmd[i];
        output.rotor_percent[i] = rotor_speed_controller(i, omega_cmd[i], (feedback != NULL) ? &feedback[i] : NULL, dt_s);
        if (output.rotor_percent[i] <= CONTROLLER_ROTOR_U_MIN_PCT || output.rotor_percent[i] >= CONTROLLER_ROTOR_U_MAX_PCT){
            output.saturated = true;
        }
    }

    output.valid = true;
}

const Controller_Output_t *Controller_GetOutput(void){
    return &output;
}
