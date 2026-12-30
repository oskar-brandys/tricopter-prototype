#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include <stdbool.h>
#include "IMU.h"

typedef struct
{
    float x;
    float y;
    float z;

    float roll;
    float pitch;
    float yaw;

    float vx;
    float vy;
    float vz;

    float p;
    float q;
    float r;

    float ax;
    float ay;
    float az;

    bool attitude_valid;
    bool mag_valid;
    bool baro_valid;
    bool position_valid;

} Estimator_State_t;


void Estimator_Init(void);

void Estimator_SetArmed(bool armed);


// Call on every fresh accelerometer + gyroscope sample
void Estimator_UpdateMotion(
    const IMU_MotionData_t *motion,
    float dt_s
);


// Call whenever a fresh magnetometer sample is available
void Estimator_UpdateMag(
    const IMU_Vectors *magnetic_field,
    float dt_s
);


// Call whenever a fresh barometer sample is available
void Estimator_UpdateBaro(
    const IMU_BaroData_t *barometer,
    float dt_s
);


const Estimator_State_t *Estimator_GetState(void);

bool Estimator_AttitudeReady(void);

bool Estimator_FullStateReady(void);

void Estimator_ResetPosition(void);


#endif
