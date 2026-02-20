#include "grasp_chassis_service.h"

namespace air_grasp_chassis {

GraspChassisService::GraspChassisService(const ros::NodeHandle& nh, const std::shared_ptr<FTServoController>& ftServoController) {
    nh_ = nh;
    ftServoController_ = ftServoController;
    setPhaseClient_ = nh_.serviceClient<grasp_chassis_comm::SetServoPhaseSrv>("set_phase_client");
    setPhaseServer_ = nh_.advertiseService("set_phase_server", &GraspChassisService::SetServoPhaseServerCallback, this);
    closeServoTorqueClient_ = nh_.serviceClient<grasp_chassis_comm::CloseServoTorqueSrv>("close_servo_torque_client");
    closeServoTorqueServer_ = nh_.advertiseService("close_servo_torque_server", &GraspChassisService::CloseServoTorqueServerCallback, this);
    servoPositionCalibrationServer_ = nh_.advertiseService("servo_position_calibration_server", &GraspChassisService::ServoPositionCalibrationServerCallback, this);
    servoPositionCalibrationCompensateServer_ = nh_.advertiseService("servo_position_calibration_compensate_server", &GraspChassisService::ServoPositionCalibrationCompensateServerCallback, this);
    chooseServerModeClient_ = nh_.serviceClient<grasp_chassis_comm::ChooseServoModeSrv>("choose_servo_mode_client");
    chooseServerModeServer_ = nh_.advertiseService("choose_servo_mode_server", &GraspChassisService::ChooseServoModeServerCallback, this);
    

}

bool GraspChassisService::SetServoPhaseClient(uint8_t id, bool directionReverse, bool highPercisionSpeedUnit, bool positionFeedbackReverse,
                    uint8_t driveBridgeMode, uint8_t speedMode, uint8_t angleFeedbackMode, uint8_t driveBoardConfig,
                    uint8_t pwmFreqMode) {
    grasp_chassis_comm::SetServoPhaseSrv srv;
    srv.request.id = id;
    srv.request.drive_direction_reverse = directionReverse;
    srv.request.high_precision_speed_unit = highPercisionSpeedUnit;
    srv.request.position_feedback_reverse = positionFeedbackReverse;
    srv.request.drive_bridge_mode = driveBridgeMode;
    srv.request.speed_mode = speedMode;
    srv.request.angle_feedback_mode = angleFeedbackMode;
    srv.request.drive_board_config = driveBoardConfig;
    srv.request.pwm_freq_mode = pwmFreqMode;
    if (setPhaseClient_.call(srv)) {
        ROS_INFO("Service SetServoPhaseSrv called successfully.\n Response: %s", srv.response.status.c_str());
        return srv.response.success;
    } else {
        ROS_ERROR("Failed to call service SetServoPhaseSrv");
        return false;
    }
}

bool GraspChassisService::SetServoPhaseServerCallback(grasp_chassis_comm::SetServoPhaseSrv::Request &req, grasp_chassis_comm::SetServoPhaseSrv::Response &res) {
    uint8_t phase = 0;
    phase |= (req.drive_direction_reverse ? 1 : 0) << 0;
    phase |= (req.drive_bridge_mode & 1) << 1;
    phase |= (req.high_precision_speed_unit ? 1 : 0) << 2;
    phase |= (req.speed_mode & 1) << 3;
    phase |= (req.angle_feedback_mode & 1) << 4;
    phase |= (req.drive_board_config & 1) << 5;
    phase |= (req.pwm_freq_mode & 1) << 6;
    phase |= (req.position_feedback_reverse ? 1 : 0) << 7;
    bool success = ftServoController_->SetPhase(req.id, phase);
    if (success) {
        res.success = true;
        res.status = "Set phase successfully.";
        ROS_INFO("SetServoPhaseSrv: Set phase successfully for ID: %d", req.id);
        return true;
    } else {
        res.success = false;
        res.status = "Failed to set phase.";
        ROS_ERROR("SetServoPhaseSrv: Failed to set phase for ID: %d", req.id);
    }
    return false;
}

bool GraspChassisService::CloseServoTorqueClient(uint8_t id) {
    grasp_chassis_comm::CloseServoTorqueSrv srv;
    srv.request.id = id;
    if (closeServoTorqueClient_.call(srv)) {
        ROS_INFO("Service CloseServoTorqueSrv called successfully.\n Response: %s", srv.response.status.c_str());
        return srv.response.success;
    } else {
        ROS_ERROR("Failed to call service CloseServoTorqueSrv");
        return false;
    }
}

bool GraspChassisService::ServoPositionCalibrationServerCallback(grasp_chassis_comm::ServoPositionCalibrationSrv::Request &req, grasp_chassis_comm::ServoPositionCalibrationSrv::Response &res) {
    bool success = ftServoController_->PositionCalibration(req.id);
    if (success) {
        res.success = true;
        res.status = "Position calibration successfully.";
        ROS_INFO("ServoPositionCalibrationSrv: Position calibration successfully for ID: %d", req.id);
        return true;
    } else {
        res.success = false;
        res.status = "Failed to calibrate position.";
        ROS_ERROR("ServoPositionCalibrationSrv: Failed to calibrate position for ID: %d", req.id);
    }
    return false;
}

bool GraspChassisService::ServoPositionCalibrationCompensateServerCallback(grasp_chassis_comm::ServoPositionCalibrationSrv::Request &req, grasp_chassis_comm::ServoPositionCalibrationSrv::Response &res) {
    bool chooseModeResult = ftServoController_->ChooseMode(req.id, static_cast<uint8_t>(WorkMode::POSITION_MODE));
    double angleModePosition = 0.;
    bool readPositionResult = ftServoController_->ReadPosition(req.id, angleModePosition);
    if(!chooseModeResult || !readPositionResult) {
        res.success = false;
        res.status = "Failed to read position in angle mode.";
        ROS_ERROR("ServoPositionCalibrationCompensateSrv: Failed to read position in angle mode for ID: %d", req.id);
        return false;
    }
    bool chooseSpeedModeResult = ftServoController_->ChooseMode(req.id, static_cast<uint8_t>(WorkMode::SPEED_MODE));
    double speedModePosition = 0.;
    readPositionResult = ftServoController_->ReadPosition(req.id, speedModePosition);
    if(!chooseSpeedModeResult || !readPositionResult) {
        res.success = false;
        res.status = "Failed to read position in speed mode.";
        ROS_ERROR("ServoPositionCalibrationCompensateSrv: Failed to read position in speed mode for ID: %d", req.id);
        return false;
    }
    double positionOffset = tf2NormalizeAngle(angleModePosition - speedModePosition);
    res.success = true;
    std::stringstream ss;
    ss << "Calculated position compensate: " << std::setprecision(6) << positionOffset << " rad for ID: " << static_cast<int>(req.id);
    res.status = ss.str();
    ROS_INFO("ServoPositionCalibrationCompensateSrv: Calculated position offset: %.4f rad for ID: %d", positionOffset, req.id);
    return true;
}

bool GraspChassisService::CloseServoTorqueServerCallback(grasp_chassis_comm::CloseServoTorqueSrv::Request &req, grasp_chassis_comm::CloseServoTorqueSrv::Response &res) {
    bool success = ftServoController_->CloseTorque(req.id);
    if (success) {
        res.success = true;
        res.status = "Closed torque successfully.";
        ROS_INFO("CloseServoTorqueSrv: Closed torque successfully for ID: %d", req.id);
        return true;
    } else {
        res.success = false;
        res.status = "Failed to close torque.";
        ROS_ERROR("CloseServoTorqueSrv: Failed to close torque for ID: %d", req.id);
    }
    return false;
}

bool GraspChassisService::ChooseServoModeClient(uint8_t id, uint8_t mode, bool save) {
    grasp_chassis_comm::ChooseServoModeSrv srv;
    srv.request.id = id;
    srv.request.mode = mode;
    srv.request.save = save;
    if (chooseServerModeClient_.call(srv)) {
        ROS_INFO("Service ChooseServoModeSrv called successfully.\n Response: %s", srv.response.status.c_str());
        return srv.response.success;
    } else {
        ROS_ERROR("Failed to call service ChooseServoModeSrv");
        return false;
    }
}

bool GraspChassisService::ChooseServoModeServerCallback(grasp_chassis_comm::ChooseServoModeSrv::Request &req, grasp_chassis_comm::ChooseServoModeSrv::Response &res) {
    bool needSave = req.save;
    if(needSave) {
        bool unlockSuccess = ftServoController_->EPROMUnlock(req.id, true);
        if (!unlockSuccess) {
            res.success = false;
            res.status = "Failed to unlock EPROM.";
            ROS_ERROR("ChooseServoModeSrv: Failed to unlock EPROM for ID: %d", req.id);
            return false;
        }
    }
    bool success = ftServoController_->ChooseMode(req.id, req.mode);
    if(needSave) {
        bool lockSuccess = ftServoController_->EPROMUnlock(req.id, false);
        if (!lockSuccess) {
            res.success = false;
            res.status = "Failed to lock EPROM.";
            ROS_ERROR("ChooseServoModeSrv: Failed to lock EPROM for ID: %d", req.id);
            return false;
        }
    }
    if (success) {
        res.success = true;
        res.status = "Chosen servo mode successfully.";
        ROS_INFO("ChooseServoModeSrv: Chosen servo mode successfully for ID: %d", req.id);
        return true;
    } else {
        res.success = false;
        res.status = "Failed to choose servo mode.";
        ROS_ERROR("ChooseServoModeSrv: Failed to choose servo mode for ID: %d", req.id);
    }
    return false;
}
}