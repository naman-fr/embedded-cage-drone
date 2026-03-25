#include "simple_ekf.h"

SimpleEKF::SimpleEKF()
{
    angle = 0.0f;
    bias = 0.0f;

    P[0][0] = 1.0f; P[0][1] = 0.0f;
    P[1][0] = 0.0f; P[1][1] = 1.0f;

    Q_angle = 0.001f;
    Q_bias = 0.003f;
    R_measure = 0.03f;
}

void SimpleEKF::predict(float gyro, float dt)
{
    float rate = gyro - bias;
    angle += dt * rate;

    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;
}

void SimpleEKF::update(float acc_angle)
{
    float y = acc_angle - angle;

    float S = P[0][0] + R_measure;

    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    angle += K0 * y;
    bias += K1 * y;

    float P00 = P[0][0];
    float P01 = P[0][1];

    P[0][0] -= K0 * P00;
    P[0][1] -= K0 * P01;
    P[1][0] -= K1 * P00;
    P[1][1] -= K1 * P01;
}

float SimpleEKF::get_angle()
{
    return angle;
}

float SimpleEKF::get_bias()
{
    return bias;
}
