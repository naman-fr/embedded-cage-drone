#include "lqr_controller.h"

LQRController::LQRController()
{
    // Pre-computed LQR gains for a simplified roll model
    k1 = 4.0f;   // roll angle gain
    k2 = 0.8f;   // roll rate gain
}

float LQRController::compute(float roll_error, float roll_rate)
{
    // u = −Kx
    return -(k1 * roll_error + k2 * roll_rate);
}
