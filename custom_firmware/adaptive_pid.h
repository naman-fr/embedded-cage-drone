#pragma once

class AdaptivePID {
public:
    AdaptivePID(float kp_base, float ki_base, float kd_base);

    float update(float error, float dt);

private:
    float kp_base;
    float ki_base;
    float kd_base;

    float integral;
    float prev_error;
};
