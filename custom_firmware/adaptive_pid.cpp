#include "adaptive_pid.h"
#include <math.h>

AdaptivePID::AdaptivePID(float kp, float ki, float kd)
{
    kp_base = kp;
    ki_base = ki;
    kd_base = kd;

    integral = 0;
    prev_error = 0;
}

float AdaptivePID::update(float error, float dt)
{
    float abs_err = fabs(error);

    float kp = kp_base * (1 + 0.5 * abs_err);
    float ki = ki_base;
    float kd = kd_base * (1 + 0.3 * abs_err);

    integral += error * dt;
    float derivative = (error - prev_error) / dt;

    prev_error = error;

    return kp * error + ki * integral + kd * derivative;
}
