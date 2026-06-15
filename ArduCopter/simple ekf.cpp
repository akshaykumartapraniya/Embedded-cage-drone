#include "simple_ekf.h"
#include <math.h>

SimpleEKF::SimpleEKF() {
    roll = pitch = bias_x = bias_y = 0.0f;
    for (int i=0; i<4; i++) for (int j=0; j<4; j++) P[i][j] = (i==j) ? 0.01f : 0.0f;
}

void SimpleEKF::predict(float gx, float gy, float dt) {
    roll += (gx - bias_x) * dt; // Predict roll state [cite: 213]
    pitch += (gy - bias_y) * dt; // Predict pitch state [cite: 214]
}

void SimpleEKF::update(float ax, float ay, float az) {
    float roll_acc = atan2f(ay, az); // Accel-based roll [cite: 223]
    float pitch_acc = atan2f(-ax, sqrtf(ay*ay + az*az)); // Accel-based pitch [cite: 223]
    float alpha = 0.02f;
    roll = roll * (1.0f - alpha) + roll_acc * alpha; // Correction step [cite: 228]
    pitch = pitch * (1.0f - alpha) + pitch_acc * alpha; // Correction step [cite: 229]
}

float SimpleEKF::get_roll() { return roll; }
float SimpleEKF::get_pitch() { return pitch; }
