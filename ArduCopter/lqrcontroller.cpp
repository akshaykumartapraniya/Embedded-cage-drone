#include "lqr_controller.h"
LQRController::LQRController() {
    k1 = 4.0f; k2 = 0.8f;
}
float LQRController::compute(float roll_error, float roll_rate) {
    return (k1 * roll_error + k2 * roll_rate);
}
