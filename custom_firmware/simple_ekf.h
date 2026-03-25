#pragma once

class SimpleEKF {
public:
    SimpleEKF();

    void predict(float gyro, float dt);
    void update(float acc_angle);

    float get_angle();
    float get_bias();

private:
    float angle;
    float bias;

    float P[2][2];

    float Q_angle;
    float Q_bias;
    float R_measure;
};
