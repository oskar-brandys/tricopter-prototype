#include "thrust_scaling.h"

#include <math.h>
#include <stdint.h>
#include <stddef.h>

static float thrust_scale =
    CONTROLLER_THRUST_SCALE_DEFAULT;

static float clampf_local(float x, float lo, float hi){
    if (x < lo)
        return lo;

    if (x > hi)
        return hi;

    return x;
}

bool ThrustScaling_Set(float scale){
    if (!isfinite(scale))
        return false;

    if (scale < 0.0f || scale > 1.0f)
        return false;

    thrust_scale = scale;

    return true;
}

float ThrustScaling_Get(void){
    return thrust_scale;
}

void apply_rotor_thrust_scale(float rotor_thrust_N[CONTROLLER_ROTOR_COUNT], float scale){
    if (rotor_thrust_N == NULL)
        return;

    scale = clampf_local(
        scale,
        0.0f,
        1.0f
    );

    for (uint8_t i = 0U;
         i < CONTROLLER_ROTOR_COUNT;
         i++)
    {
        rotor_thrust_N[i] *= scale;
    }
}
