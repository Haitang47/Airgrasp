#ifndef _GRASP_PID_H_
#define _GRASP_PID_H_

#include <algorithm>
#include <cmath>
#include <limits>

#include "grasp_config.h"

namespace air_grasp_chassis {

class VelocityCommandPID {
public:
    VelocityCommandPID(const GraspPIDParams& param);
    ~VelocityCommandPID() = default;

    void UpdateParams(const GraspPIDParams& param);
    void SetCurrent(double angle, double velocity);
    void SetTarget(double angle, double velocity);
    void ResetIntegral();
    double ComputeCommand(double dt);

    
private:
    GraspPIDParams param_;
    double currentAngle_ = 0.0; // rad
    double currentVelocity_ = 0.0; // rad/s
    double targetAngle_ = 0.0; // rad
    double targetVelocity_ = 0.0; // rad/s
    double integral_ = 0.0;
    std::mutex mutex_;
};

class VelocityToRatioPID {
public:
    VelocityToRatioPID(const GraspPIDParams& param);
    ~VelocityToRatioPID() = default;

    void UpdateParams(const GraspPIDParams& param);
    void SetTargetVelocity(double velocity);
    void SetCurrentVelocity(double velocity);
    void ResetIntegral();
    double ComputeRatio(double dt);

private:
    GraspPIDParams param_;
    double targetVelocity_ = 0.0; // rad/s
    double currentVelocity_ = 0.0; // rad/s
    double integral_ = 0.0;
    std::mutex mutex_;
};

}

#endif
