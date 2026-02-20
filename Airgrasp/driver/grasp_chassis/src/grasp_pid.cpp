#include "grasp_pid.h"

namespace air_grasp_chassis {

// ================= VelocityCommandPID =================
VelocityCommandPID::VelocityCommandPID(const GraspPIDParams& param) {
    param_ = param;
}

void VelocityCommandPID::UpdateParams(const GraspPIDParams& param) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(param_ != param) param_ = param;
}

void VelocityCommandPID::SetTarget(double angle, double velocity) {
    std::lock_guard<std::mutex> lock(mutex_);
    targetAngle_ = angle;
    targetVelocity_ = velocity;
}

void VelocityCommandPID::SetCurrent(double angle, double velocity) {
    std::lock_guard<std::mutex> lock(mutex_);
    currentAngle_ = angle;
    currentVelocity_ = velocity;
}

void VelocityCommandPID::ResetIntegral() {
    std::lock_guard<std::mutex> lock(mutex_);
    integral_ = 0.0;
}

// return robot velocity command (rad/s)
double VelocityCommandPID::ComputeCommand(double dt) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(dt <= 0.0) {
        return 0.0;
    }
    double positionError = tf2NormalizeAngle(targetAngle_ - currentAngle_);
    double velocityError = targetVelocity_ - currentVelocity_;
    integral_ += positionError * dt;    
    double command = param_.kp * positionError + param_.ki * integral_ + param_.kd * velocityError;
    ROS_INFO("PID ComputeCommand: targetAngle=%.3f, currentAngle=%.3f, positionError=%.3f, targetVelocity=%.3f, currentVelocity=%.3f, velocityError=%.3f, command=%.3f",
             targetAngle_, currentAngle_, positionError, targetVelocity_, currentVelocity_, velocityError, command);
    return command;
}


// ================= VelocityToRatioPID =================
VelocityToRatioPID::VelocityToRatioPID(const GraspPIDParams& param) {
    param_ = param;
}

void VelocityToRatioPID::UpdateParams(const GraspPIDParams& param) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(param_ != param) param_ = param;
}

void VelocityToRatioPID::SetTargetVelocity(double velocity) {
    std::lock_guard<std::mutex> lock(mutex_);
    targetVelocity_ = velocity;
}

void VelocityToRatioPID::SetCurrentVelocity(double velocity) {
    std::lock_guard<std::mutex> lock(mutex_);
    currentVelocity_ = velocity;
}

void VelocityToRatioPID::ResetIntegral() {
    std::lock_guard<std::mutex> lock(mutex_);
    integral_ = 0.0;
}

double VelocityToRatioPID::ComputeRatio(double dt) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (dt <= 0.0) {
        return 0.0;   // 或者返回上一次的 ratio，看你需求
    }

    // 1. 误差：目标速度 - 当前速度（单位 rad/s）
    double velocityError = targetVelocity_ - currentVelocity_;

    // 2. 积分项
    integral_ += velocityError * dt;

    // 2.1 防止积分项爆炸（anti-windup）
    const double INTEGRAL_LIMIT = 50.0;  // 可以以后根据效果再调
    if (integral_ >  INTEGRAL_LIMIT) integral_ =  INTEGRAL_LIMIT;
    if (integral_ < -INTEGRAL_LIMIT) integral_ = -INTEGRAL_LIMIT;

    // 3. PI 输出（未限幅）
    double u = param_.kp * velocityError + param_.ki * integral_;

    // 4. 映射为 [-1, 1] 的百分比
    double ratio = u;
    if (ratio >  1.0) ratio =  1.0;
    if (ratio < -1.0) ratio = -1.0;

    ROS_INFO("VelocityToRatioPID ComputeRatio: "
             "targetVelocity=%.3f, currentVelocity=%.3f, velocityError=%.3f, "
             "u=%.3f, ratio=%.3f, intergral=%.3f, kp=%.3f, ki=%.3f",
             targetVelocity_, currentVelocity_, velocityError, u, ratio, integral_, param_.kp, param_.ki);

    return ratio;
}



}