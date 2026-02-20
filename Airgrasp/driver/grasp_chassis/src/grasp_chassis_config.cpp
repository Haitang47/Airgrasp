#include "grasp_config.h"

namespace air_grasp_chassis {

GraspChassisConfig::GraspChassisConfig() {
    LoadParam();
    dynamic_reconfigure::Server<grasp_chassis::PIDConfig>::CallbackType f;
    f = boost::bind(&GraspChassisConfig::SetupPIDDynamicReconfigure, this, _1, _2);
    pidConfigReconfigureServer_.setCallback(f);
}

void GraspChassisConfig::LoadParam() {
    // FT params
    ros::NodeHandle nh("~");
    nh.param("FTServoConfig/device_name", ftServo_.device_name, std::string("/dev/ttyUSB0"));
    nh.param("FTServoConfig/baud_rate", ftServo_.baud_rate, 115200);
    nh.param("FTServoConfig/normal_speed", ftServo_.normal_speed, 21.9);
    nh.param("FTServoConfig/slow_speed", ftServo_.slow_speed, 21.9);
    nh.param("FTServoConfig/fast_speed", ftServo_.fast_speed, 21.9);
    nh.param("FTServoConfig/gripper_id", ftServo_.gripper_id, 0);
    nh.param("FTServoConfig/open_position", ftServo_.open_position, 1000);
    nh.param("FTServoConfig/close_position", ftServo_.close_position, 0);
    XmlRpc::XmlRpcValue servoParams;
    nh.getParam("FTServoConfig/servo_parameters", servoParams);
    {
        std::lock_guard<std::mutex> lock(configMutex_);
        servoInitialCommands_ = ParseFTServoConfig(servoParams);
    }
    XmlRpc::XmlRpcValue pidParams;
    nh.getParam("FTServoPID", pidParams);
    {
        std::lock_guard<std::mutex> lock(configMutex_);
        servoPidParamsMap_ = ParsePIDConfig(pidParams);
    }
    XmlRpc::XmlRpcValue ratioPidParams;
    nh.getParam("FTServoRatioPID", ratioPidParams);
    {
        std::lock_guard<std::mutex> lock(configMutex_);
        servoRatioPidParamsMap_ = ParsePIDConfig(ratioPidParams);
    }

    // LZ params
    nh.param("LZMotorConfig/device_name", lzMotor_.device_name, std::string("can0"));
    nh.param("LZMotorConfig/can_id", lzMotor_.canID, 0x07F);
    nh.param("LZMotorConfig/kp", lzMotor_.kp, 10.0);
    nh.param("LZMotorConfig/kd", lzMotor_.kd, 2.5);
    nh.param("LZMotorConfig/normal_speed", lzMotor_.normal_speed, 1.0);
    nh.param("LZMotorConfig/slow_speed", lzMotor_.slow_speed, 1.0);
    nh.param("LZMotorConfig/fast_speed", lzMotor_.fast_speed, 1.0);

    // This is deep copy
    // if not, use memory copy or override operator=
    ftServoBackup_ = ftServo_;
    lzMotorBackup_ = lzMotor_;
}

std::unordered_map<uint8_t, ServoCommand> GraspChassisConfig::ParseFTServoConfig(XmlRpc::XmlRpcValue servoParams) {
    std::map<std::string, XmlRpc::XmlRpcValue> paramsMap;
    std::unordered_map<uint8_t, ServoCommand> servoInitialCommands;
    if(servoParams.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
        ROS_ERROR("FTServoConfig/servo_params is not a Struct (YAML dictionary)");
        return servoInitialCommands;
    }
    servoInitialCommands.reserve(servoParams.size());
    for(auto it = servoParams.begin(); it != servoParams.end(); ++it) {
        const std::string key = it->first;
        XmlRpc::XmlRpcValue& val = it->second;
        if(val.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
            ROS_WARN("FTServoConfig/servo_params/%s is not a Struct, skip", key.c_str());
            continue;
        }
        if(!val.hasMember("id") || !val.hasMember("compensate_angle_rad") || !val.hasMember("mode")){
            ROS_WARN("FTServoConfig/servo_params/%s missing 'id' or 'compensate_angle_rad', skip",
                    key.c_str());
            continue;
        }
        int id_raw = 0;
        int mode_raw = 0;
        double compensate = 0.0;
        try {
            id_raw = static_cast<int>(val["id"]);
            mode_raw = static_cast<int>(val["mode"]);
            XmlRpc::XmlRpcValue& off_val = val["compensate_angle_rad"];
            if (off_val.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
                compensate = static_cast<double>(off_val);
            } else if (off_val.getType() == XmlRpc::XmlRpcValue::TypeInt) {
                compensate = static_cast<double>(off_val);
            } else {
                ROS_WARN("Invalid type for 'compensate_angle_rad' in FTServoConfig/servo_params/%s, skip",
                        key.c_str());
                continue;
            }
        } catch (...) {
            ROS_WARN("Invalid 'id' type in FTServoConfig/servo_params/%s, skip", key.c_str());
            continue;
        }
        ServoCommand cmd;
        cmd.id           = static_cast<uint8_t>(id_raw);
        cmd.positionRad  = 0.0;
        cmd.compensateAngleRad  = compensate;
        cmd.speedRad     = 0.0;
        cmd.sign         = true;
        cmd.zeroPosition = STSInterface::ZERO_POS;
        cmd.operation    = OperationType::IDLE;
        switch(static_cast<uint8_t>(mode_raw)) {
            case 0:
                cmd.mode = WorkMode::POSITION_MODE;
                break;
            case 1:
                cmd.mode = WorkMode::SPEED_MODE;
                break;
            case 2:
                cmd.mode = WorkMode::OPEN_PWM_MODE;
                break;
            default:
                cmd.mode = WorkMode::IDLE_MODE;
                ROS_WARN("Invalid 'mode' value in FTServoConfig/servo_params/%s, set to IDLE_MODE", key.c_str());
                break;
        }
        servoInitialCommands.insert({cmd.id, cmd});
    }
    if (servoInitialCommands.empty()) {
        ROS_WARN("FTServoConfig: no valid servo_params loaded.");
    }
    return servoInitialCommands;
}

std::unordered_map<int, GraspPIDParams> GraspChassisConfig::ParsePIDConfig(XmlRpc::XmlRpcValue pidParams) {
    std::map<std::string, XmlRpc::XmlRpcValue> paramsMap;
    std::unordered_map<int, GraspPIDParams> pidParamsMap;
    if(pidParams.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
        ROS_ERROR("PID parameters is not an Array (YAML list)");
        return pidParamsMap;
    }
    pidParamsMap.reserve(pidParams.size());
    for(auto it = pidParams.begin(); it != pidParams.end(); ++it) {
        const std::string key = it->first;
        XmlRpc::XmlRpcValue& val = it->second;
        if(val.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
            ROS_WARN("PID parameter %s is not a Struct, skip", key.c_str());
            continue;
        }
        int id = 0;
        double kp = 0.0;
        double ki = 0.0;
        double kd = 0.0;
        try {
            id = static_cast<int>(val["id"]);
            kp = static_cast<double>(val["kp"]);
            ki = static_cast<double>(val["ki"]);
            kd = static_cast<double>(val["kd"]);
        } catch (...) {
            ROS_WARN("Invalid PID parameters in %s, skip", key.c_str());
            continue;
        }
        GraspPIDParams pidParam;
        pidParam.id = static_cast<uint8_t>(id);
        pidParam.kp = kp;
        pidParam.ki = ki;
        pidParam.kd = kd;
        pidParamsMap.insert({id, pidParam});
    }
    return pidParamsMap;
}

void GraspChassisConfig::SetupPIDDynamicReconfigure(grasp_chassis::PIDConfig &config, uint32_t level) {
    std::lock_guard<std::mutex> lock(configMutex_);
    int currentID = config.servo_id;
    if (currentID != lastPIDConfigID_) {
        lastPIDConfigID_ = currentID;
        auto it = servoPidParamsMap_.find(currentID);
        if (it != servoPidParamsMap_.end()) {
            config.kp = it->second.kp;
            config.ki = it->second.ki;
            config.kd = it->second.kd;
        } else {
            ROS_WARN("No PID parameters found for servo ID %d", currentID);
        }
        auto ratioIt = servoRatioPidParamsMap_.find(currentID);
        if (ratioIt != servoRatioPidParamsMap_.end()) {
            config.kp_ratio = ratioIt->second.kp;
            config.ki_ratio = ratioIt->second.ki;
            config.kd_ratio = ratioIt->second.kd;
        } else {
            ROS_WARN("No RATIO PID parameters found for servo ID %d", currentID);
        }
        return;
    }
    GraspPIDParams currentPIDParam = servoPidParamsMap_[currentID];
    currentPIDParam.id = currentID;
    currentPIDParam.kp = config.kp;
    currentPIDParam.ki = config.ki;
    currentPIDParam.kd = config.kd;
    servoPidParamsMap_[currentID] = currentPIDParam;

    GraspPIDParams ratioPIDParam = servoRatioPidParamsMap_[currentID];
    ratioPIDParam.id = currentID;
    ratioPIDParam.kp = config.kp_ratio;
    ratioPIDParam.ki = config.ki_ratio;
    ratioPIDParam.kd = config.kd_ratio;
    servoRatioPidParamsMap_[currentID] = ratioPIDParam;
}

}