#ifndef _GRASP_CONFIG_H_
#define _GRASP_CONFIG_H_

#include <string>
#include <ros/ros.h>
#include <xmlrpcpp/XmlRpcValue.h>
#include <dynamic_reconfigure/server.h>
#include <grasp_chassis/PIDConfig.h>

#include "controller/ft_servo_controller.h"

// Configuration structures for GraspChassis
namespace air_grasp_chassis {

struct GraspPIDParams {
    uint8_t id = 0;
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    static constexpr double EPS = 1e-6;
    bool operator==(const GraspPIDParams& other) const {
        return id == other.id &&
               std::fabs(kp - other.kp) < EPS &&
               std::fabs(ki - other.ki) < EPS &&
               std::fabs(kd - other.kd) < EPS;
    }
    bool operator!=(const GraspPIDParams& other) const {
        return !(*this == other);
    }
};

struct FTServoConfig {
    std::string device_name = "/dev/ttyUSB0";
    int baud_rate = 115200;
    double normal_speed = 21.9; // rpm
    double slow_speed = 21.9;
    double fast_speed = 21.9;
    int gripper_id = 0;
    int open_position = 1000; // open position
    int close_position = 0; // close position
};

struct LZMotorConfig {
    std::string device_name = "can0";
    int canID = 0x07F;
    double kp = 10.0;
    double kd = 2.5;
    double normal_speed = 1.0; // rad / s
    double slow_speed = 1.0;
    double fast_speed = 1.0;
};


class GraspChassisConfig {
public:
    GraspChassisConfig();
    ~GraspChassisConfig() = default;

    std::unordered_map<uint8_t, ServoCommand> GetServoInitialCommands() {
        std::lock_guard<std::mutex> lock(configMutex_);
        return servoInitialCommands_;
    }

    std::unordered_map<int, GraspPIDParams> GetPIDParamsMap() {
        std::lock_guard<std::mutex> lock(configMutex_);
        return servoPidParamsMap_;
    }

    std::unordered_map<int, GraspPIDParams> GetRatioPIDParamsMap() {
        std::lock_guard<std::mutex> lock(configMutex_);
        return servoRatioPidParamsMap_;
    }

public:
    FTServoConfig ftServo_;
    FTServoConfig ftServoBackup_;
    LZMotorConfig lzMotor_;
    LZMotorConfig lzMotorBackup_;

private:
    void LoadParam();
    std::unordered_map<uint8_t, ServoCommand> ParseFTServoConfig(XmlRpc::XmlRpcValue servoParams);
    std::unordered_map<int, GraspPIDParams> ParsePIDConfig(XmlRpc::XmlRpcValue pidParams);
    void SetupPIDDynamicReconfigure(grasp_chassis::PIDConfig &config, uint32_t level);

private:
    dynamic_reconfigure::Server<grasp_chassis::PIDConfig> pidConfigReconfigureServer_;
    int lastPIDConfigID_ = -1;
    std::unordered_map<uint8_t, ServoCommand> servoInitialCommands_;
    std::unordered_map<int, GraspPIDParams> servoPidParamsMap_;
    std::unordered_map<int, GraspPIDParams> servoRatioPidParamsMap_;
    std::mutex configMutex_;

};


}


#endif