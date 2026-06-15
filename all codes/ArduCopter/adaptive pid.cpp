#include "adaptive_pid.h"
#include <math.h>

AdaptivePID::AdaptivePID(float kp, float ki, float kd) {
    kp_base = kp; //
    ki_base = ki; //
    kd_base = kd; //
    integral = 0.0f; //
    prev_error = 0.0f; //
}

float AdaptivePID::update(float error, float dt) {
    // Prevent division by zero if dt is somehow zero
    if (dt <= 0.0f) {
        return 0.0f;
    }

    float abs_err = fabsf(error); //
    
    // Adaptive gains based on error magnitude
    float kp = kp_base * (1.0f + 0.5f * abs_err); //
    float ki = ki_base; //
    float kd = kd_base * (1.0f + 0.3f * abs_err); //
    
    integral += error * dt; //
    float derivative = (error - prev_error) / dt; //
    prev_error = error; //
    
    return (kp * error) + (ki * integral) + (kd * derivative); //
}
