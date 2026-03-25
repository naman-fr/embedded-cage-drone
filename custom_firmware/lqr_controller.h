#pragma once

class LQRController {
public:
    LQRController();

    float compute(float roll_error, float roll_rate);

private:
    float k1;
    float k2;
};
