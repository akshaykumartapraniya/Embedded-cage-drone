#include "Copter.h"
#include "simple_ekf.h"
#include "lqr_controller.h"
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

// Keep these static so they persist between loops
static SimpleEKF ekf;
static LQRController lqr;
static int log_counter = 0;

void Copter::run_custom_controller() {
    // 1. Timing logic
    static uint32_t last_time = 0;
    uint32_t now = AP_HAL::micros();
    
    if (last_time == 0) { 
        last_time = now; 
        return; 
    }
    
    float dt = (now - last_time) * 1e-6f; 
    last_time = now;
    
    // Sanity check on delta time
    if (dt <= 0.0f || dt > 0.05f) {
        return;
    }

    // 2. Data Acquisition
    // Using ahrs and motors directly as they are members of the Copter class
    Vector3f gyro = ahrs.get_gyro();
    Vector3f accel = ahrs.get_accel();

    // 3. State Estimation (Simple EKF)
    ekf.predict(gyro.x, gyro.y, dt); 
    ekf.update(accel.x, accel.y, accel.z); 

    // 4. Control Law (LQR)
    float roll_error = 0.0f - ekf.get_roll();
    float output = lqr.compute(roll_error, gyro.x); 

    // 5. Actuation
    if (motors != nullptr) {
        motors->set_roll(output); 
    }

    // 6. Telemetry/Logging (Every 200 iterations)
    if ((++log_counter % 200) == 0) { 
        gcs().send_text(MAV_SEVERITY_INFO, "dt:%.4f err:%.2f roll:%.2f out:%.2f", 
                       (double)dt, (double)roll_error, (double)ekf.get_roll(), (double)output);
    }
}
