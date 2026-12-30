#ifndef THRUST_SCALING_H
#define THRUST_SCALING_H

#include <stdbool.h>

#define CONTROLLER_THRUST_SCALE_DEFAULT  0.01f
#define CONTROLLER_ROTOR_COUNT           3U

bool ThrustScaling_Set(float scale);
float ThrustScaling_Get(void);

void apply_rotor_thrust_scale(float rotor_thrust_N[CONTROLLER_ROTOR_COUNT], float scale);

#endif
