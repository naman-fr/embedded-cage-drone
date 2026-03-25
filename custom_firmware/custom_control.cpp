#include "Copter.h"
#include <AP_HAL/AP_HAL.h>
#include "simple_ekf.h"
#include "adaptive_pid.h"
#include "lqr_controller.h"

extern const AP_HAL::HAL& hal;

// ================= SIMPLE PID =================

class SimplePID {
public:
    SimplePID(float kp, float ki, float kd)
        : Kp(kp), Ki(ki), Kd(kd), integral(0), prev_error(0) {}

    float update(float error, float dt) {
        integral += error * dt;
        float derivative = (error - prev_error) / dt;
        prev_error = error;
        return Kp*error + Ki*integral + Kd*derivative;
    }

private:
    float Kp, Ki, Kd;
    float integral;
    float prev_error;
};

// ================= SIMPLE KALMAN =================

class SimpleKF {
public:
    SimpleKF(float q, float r)
        : Q(q), R(r), x(0), P(1) {}

    float update(float z) {
        P = P + Q;
        float K = P / (P + R);
        x = x + K*(z - x);
        P = (1 - K)*P;
        return x;
    }

private:
    float Q, R;
    float x, P;
};

// ================= INSTANCES =================

static SimplePID roll_pid(0.1f, 0.0f, 0.02f);
static SimpleKF gyro_kf(0.0005f, 0.02f);
static SimpleEKF ekf;
static AdaptivePID adaptive_pid(0.15f, 0.01f, 0.03f);
static LQRController lqr;
// ================= MAIN FUNCTION =================

void Copter::run_custom_controller()
{
    static uint32_t last_time = 0;
    uint32_t now = AP_HAL::micros();

    if (last_time == 0) {
        last_time = now;
        return;
    }

    float dt = (now - last_time) * 1e-6f;
    last_time = now;

    if (dt <= 0 || dt > 0.05f) return;
    Vector3f gyro = ahrs.get_gyro();
    Vector3f accel = ahrs.get_accel();

    // Convert accel → roll ang
	float acc_roll = atan2f(accel.y, accel.z);

    ekf.predict(gyro.x, dt);
    ekf.update(acc_roll);

    float roll_est = ekf.get_angle();
    float bias_est = ekf.get_bias();

    float residual = acc_roll - roll_est;

    float roll_error = 0.0f - roll_est;
    float roll_rate = gyro.x - bias_est;

    float output = lqr.compute(roll_error, roll_rate);

    if (output > 1.0f) output = 1.0f;
    if (output < -1.0f) output = -1.0f;

    motors->set_roll(output);

    if (fabsf(residual) > 0.5f) {
        gcs().send_text(MAV_SEVERITY_WARNING,
            "FAULT DETECTED: residual=%f", residual);
    }

    gcs().send_text(MAV_SEVERITY_INFO,
        "dt:%f roll:%f bias:%f res:%f out:%f",
        dt, roll_est, bias_est, residual, output);
}

