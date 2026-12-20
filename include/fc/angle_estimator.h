#pragma once

#include "fc/math.h"// calling vec3 and eulerangles

namespace fc {// following names in fc namespace

struct IMUSample {
    Vec3 gyro{}; // angular veloricity about xyz in rad per second 
    Vec3 accel{};  //(0, 0, -9.81) force along body in xyz in m/s^2
};

struct EstimatorParams {// angle estimator settings
    //How slowly the accelerometer corrects the gyro.
    double filterTimeConst = 0.5;// filter time constant in seconds 
    double wakeUpTime = 1.0;// seconds of calibration time required at startup
    double accel_tolerance = 0.5;// allowing fractiona deviation from 1 g during tilt correction
};


class AngleEstimator {//object definition
public:
    explicit AngleEstimator(EstimatorParams params = {});

    void update(const IMUSample& sample, double dt);

    // Best guess of rpy.
    EulerAngles angle() const { return angle_; }

    // latest bias corrected gyro.
    Vec3 angularRates() const { return angularRates_; }

    Vec3 gyroBias() const { return gyroBias_; }

    // False until calibration's finished.
    bool ready() const { return ready_; }

    void reset();

    // Roll and pitch implied by 1 accelerometer reading (yaw always 0).
    static EulerAngles tiltFromAccel(const Vec3& accel);

private:
    EstimatorParams params_;

    EulerAngles angle_{};   // current best guess
    Vec3 angularRates_{};   
    Vec3 gyroBias_{};

    // Calibration sticky notes.
    Vec3 gyro_sum_{};
    Vec3 accel_sum_{};
    int calibration_samples_ = 0;
    double calibration_elapsed_ = 0.0;
    bool ready_ = false;
};

} // namespace fc
