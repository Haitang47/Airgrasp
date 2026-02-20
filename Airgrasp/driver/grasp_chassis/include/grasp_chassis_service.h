#ifndef _GRASP_CHASSIS_SERVICE_H_
#define _GRASP_CHASSIS_SERVICE_H_

#include <ros/ros.h>
#include <tf2/utils.h>
#include <grasp_chassis_comm/SetServoPhaseSrv.h>
#include <grasp_chassis_comm/CloseServoTorqueSrv.h>
#include <grasp_chassis_comm/ChooseServoModeSrv.h>
#include <grasp_chassis_comm/ServoPositionCalibrationSrv.h>

#include "controller/ft_servo_controller.h"

namespace air_grasp_chassis {

class GraspChassisService {
public:
    GraspChassisService(const ros::NodeHandle& nh, const std::shared_ptr<FTServoController>& ftServoController);
    ~GraspChassisService() = default;

    bool SetServoPhaseClient(uint8_t id, bool directionReverse = false, bool highPercisionSpeedUnit = false, bool positionFeedbackReverse = false,
                        uint8_t driveBridgeMode = 0, uint8_t speedMode = 0, uint8_t angleFeedbackMode = 0, uint8_t driveBoardConfig = 0,
                        uint8_t pwmFreqMode = 0);
    bool CloseServoTorqueClient(uint8_t id);
    bool ChooseServoModeClient(uint8_t id, uint8_t mode, bool save = false);

private:
    bool SetServoPhaseServerCallback(grasp_chassis_comm::SetServoPhaseSrv::Request &req, grasp_chassis_comm::SetServoPhaseSrv::Response &res);
    bool CloseServoTorqueServerCallback(grasp_chassis_comm::CloseServoTorqueSrv::Request &req, grasp_chassis_comm::CloseServoTorqueSrv::Response &res);
    bool ServoPositionCalibrationServerCallback(grasp_chassis_comm::ServoPositionCalibrationSrv::Request &req, grasp_chassis_comm::ServoPositionCalibrationSrv::Response &res);
    bool ServoPositionCalibrationCompensateServerCallback(grasp_chassis_comm::ServoPositionCalibrationSrv::Request &req, grasp_chassis_comm::ServoPositionCalibrationSrv::Response &res);
    bool ChooseServoModeServerCallback(grasp_chassis_comm::ChooseServoModeSrv::Request &req, grasp_chassis_comm::ChooseServoModeSrv::Response &res);

private:
    ros::NodeHandle nh_;
    std::shared_ptr<FTServoController> ftServoController_ = nullptr;
    ros::ServiceClient setPhaseClient_;
    ros::ServiceServer setPhaseServer_;
    ros::ServiceClient closeServoTorqueClient_;
    ros::ServiceServer closeServoTorqueServer_;
    ros::ServiceServer servoPositionCalibrationServer_;
    ros::ServiceServer servoPositionCalibrationCompensateServer_;
    ros::ServiceClient chooseServerModeClient_;
    ros::ServiceServer chooseServerModeServer_;
    
};

}

#endif
