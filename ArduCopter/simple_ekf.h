#pragma once
class SimpleEKF {
public:
    SimpleEKF();
    void predict(float gx, float gy, float dt);
    void update(float ax, float ay, float az);
    float get_roll();
    float get_pitch();
private:
    float roll, pitch, bias_x, bias_y, P[4][4];
};
