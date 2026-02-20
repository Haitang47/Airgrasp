#include "grasp_chassis.h"

namespace air_grasp_chassis
{
void GraspChassis::Initialize() {
    if (!initialize_) {
        config_ = std::make_shared<GraspChassisConfig>();
        // open FTServo
        ftServoController_ = std::make_shared<FTServoController>(config_->GetServoInitialCommands(), nh_, config_->ftServo_.baud_rate, config_->ftServo_.device_name);
        service_ = std::make_shared<GraspChassisService>(nh_, ftServoController_);
        auto pidParamsMap = config_->GetPIDParamsMap();
        // init servo PID controllers
        for(const auto& kv : pidParamsMap) {
            int id = kv.first;
            const auto& param = kv.second;
            ftServoPIDMap_[id] = std::make_unique<VelocityCommandPID>(param);
        }
        for(const auto& kv : config_->GetRatioPIDParamsMap()) {
            int id = kv.first;
            const auto& param = kv.second;
            ftServoRatioPIDMap_[id] = std::make_unique<VelocityToRatioPID>(param);
        }
        servoPIDControlThread_ = std::thread(std::bind(&GraspChassis::ServoPIDControlThread, this));
        servoRawMsgSub_ = nh_.subscribe("ft_servo_feedback", 10, &GraspChassis::ServoFeedbackCallback, this);

        // open LZMotor
        // lzMotor_ = std::make_shared<RobMotorMIT::MotorCommand>(config_->lzMotor_.device_name, config_->lzMotor_.canID, config_->lzMotor_.kp, config_->lzMotor_.kd);
        // lzMotor_->ConnetCan(config_->lzMotor_.device_name);
        // lzMotorCmd_.position = 0.0;
        // lzMotorCmd_.speed = 1.0;
        // lzMotor_->EnableMotor();
        // lzMotor_->PublishCANMessage(1, 0);

        graspPIDCmdSub_ = nh_.subscribe("grasp_pid_cmd", 10, &GraspChassis::GraspPIDCmdCallback, this);
        graspCmdSub_ = nh_.subscribe("grasp_cmd", 10, &GraspChassis::GraspCmdCallback, this);
        graspSpeedCmdSub_ = nh_.subscribe("grasp_speed_cmd", 10, &GraspChassis::GraspSpeedCmdCallback, this);
        
        // Initialize threads
        // lzMotorSendThread_ = new std::thread(std::bind(&GraspChassis::LZMotorSendThread, this));
        // lzMotorRecvThread_ = new std::thread(std::bind(&GraspChassis::LZMotorRecvThread, this));

        
        ROS_INFO("GraspChassis initialized.");
        initialize_ = true;
    } else {
        ROS_WARN("GraspChassis is already initialized.");
    }
}


GraspChassis::~GraspChassis() {
    onDestruction_.store(true);
    if(servoPIDControlThread_.joinable()) servoPIDControlThread_.join();

    // delete threads
    // threadInturrupt_ = true;
    // lzMotorSendThreadCond_.notify_one();
    // lzMotorSendThread_->join();
    // delete lzMotorSendThread_;
    // lzMotorRecvThreadCond_.notify_one();
    // lzMotorRecvThread_->join();
    // delete lzMotorRecvThread_;

    service_.reset();
    ftServoController_.reset();
    config_.reset();
    ROS_INFO("GraspChassis destroyed.");
}

void GraspChassis::GraspPIDCmdCallback(const grasp_chassis_comm::GraspPIDCmdMsg::ConstPtr& msg) {
    auto it = ftServoPIDMap_.find(msg->id);
    if(it != ftServoPIDMap_.end()) {
        const auto& pidController = it->second;
        pidController->SetTarget(msg->position, msg->speed);
        ROS_INFO("Received GraspPIDCmd for ID %d: position=%f, speed=%f", msg->id, msg->position, msg->speed);
    } else {
        ROS_WARN("Received GraspPIDCmd for unknown ID %d", msg->id);
    }
}

void GraspChassis::ServoPIDControlThread() {
    ros::Rate loopRate(50);
    while(nh_.ok() && !onDestruction_.load()) {
        auto servoPidParam = config_->GetPIDParamsMap();
        auto servoRatioPidParam = config_->GetRatioPIDParamsMap();
        // std::unordered_map<int, double> ratioCmd;
        for(auto& kv : ftServoPIDMap_) {
            int id = kv.first;
            auto& pidController = kv.second;
            pidController->UpdateParams(servoPidParam.at(id));
            // double commandVelocity = pidController->ComputeCommand(0.02); // 50 Hz
            
            // ratioCmd.insert({id, commandVelocity});
            double commandVelocity = graspSpeed_.load();
            ftServoController_->SetCloseLoopSpeed(id, commandVelocity);
            ROS_INFO("Servo ID %d: command velocity=%f", id, commandVelocity);
        }
        
        // for(auto& kv : ftServoRatioPIDMap_) {
        //     int id = kv.first;
        //     auto& ratioController = kv.second;
        //     ratioController->UpdateParams(servoRatioPidParam.at(id));
        //     ratioController->SetTargetVelocity(ratioCmd.at(id));
        //     double ratio = ratioController->ComputeRatio(0.02); // 50 Hz
        //     // ftServoController_->SetOpenLoopSpeed(id, ratio);
        // }
        loopRate.sleep();
    }
}

void GraspChassis::ServoFeedbackCallback(const grasp_chassis_comm::FTServoAllFeedbackRawMsg::ConstPtr& msg) {
    for(const auto& feedback : msg->servos) {
        int id = feedback.id;
        auto it = ftServoPIDMap_.find(id);
        if(it != ftServoPIDMap_.end()) {
            const auto& pidController = it->second;
            pidController->SetCurrent(feedback.position, feedback.speed);
        }
        auto ratioIt = ftServoRatioPIDMap_.find(id);
        if(ratioIt != ftServoRatioPIDMap_.end()) {
            const auto& ratioController = ratioIt->second;
            ratioController->SetCurrentVelocity(feedback.speed);
        }
    }
}

void GraspChassis::GraspSpeedCmdCallback(const grasp_chassis_comm::GraspSpeedCmdMsg::ConstPtr& msg) {
    auto it = ftServoPIDMap_.find(msg->id);
    if(it != ftServoPIDMap_.end()) {
        graspSpeed_.store(msg->speed); 
        ROS_INFO("Received GraspSpeedCmd for ID %d: speed=%f", msg->id, msg->speed);
    } else {
        ROS_WARN("Received GraspSpeedCmd for unknown ID %d", msg->id);
    }
}

double GraspChassis::TransferLZMotorSpeed(const grasp_chassis_comm::SpeedLevelMsg& level) {
    switch(level.level) {
        case grasp_chassis_comm::SpeedLevelMsg::NORMAL:
            return config_->lzMotor_.normal_speed;
        case grasp_chassis_comm::SpeedLevelMsg::SLOW:
            return config_->lzMotor_.slow_speed;
        case grasp_chassis_comm::SpeedLevelMsg::FAST:
            return config_->lzMotor_.fast_speed;
        default:
            ROS_WARN("Unknown speed level, using normal speed.");
            return config_->lzMotor_.normal_speed;
    }
}

void GraspChassis::GraspCmdCallback(const grasp_chassis_comm::GraspCmdMsg::ConstPtr& msg) {
    GraspCMD graspCmd;
    DispatchGraspCmd(msg, graspCmd);
    switch(graspCmd.result) {
    case DispatchResult::INVALID_CMD:
        ROS_WARN("Received invalid command.");
        break;
    case DispatchResult::FT_SERVO_CMD:
        ftServoCmds_.at(graspCmd.ftCmd.id - 1) = graspCmd.ftCmd;
        ROS_INFO("Received FTServo command for ID %d.", graspCmd.ftCmd.id);
        break;
    case DispatchResult::LZ_MOTOR_CMD:
        lzMotorCmd_ = graspCmd.lzCmd;
        ROS_INFO("Received LZMotor command, position:%f speed:%f.", graspCmd.lzCmd.position, graspCmd.lzCmd.speed);
        break;
    case DispatchResult::UNKNOWN_MANUFACTURER:      
        ROS_ERROR("Received command with unknown manufacturer type.");
        break;
    }
}

void GraspChassis::DispatchGraspCmd(const grasp_chassis_comm::GraspCmdMsg::ConstPtr& msg, GraspCMD& graspCmd) {
    DispatchResult result = DispatchResult::INVALID_CMD;
    // if(msg->manufacturer.name == grasp_chassis_comm::ManufacturerMsg::FTSERVO) {
    //     result = DispatchResult::FT_SERVO_CMD;
    //     // Process FTServo commands
    //     if(msg->id > ftServoCmds_.size()) {
    //         result = DispatchResult::INVALID_CMD;
    //     }
    //     else if(msg->id == config_->ftServo_.gripper_id) {
    //         graspCmd.ftCmd.id = msg->id;
    //         switch (msg->operate.type) {
    //         case grasp_chassis_comm::OperationMsg::OPEN:
    //             graspCmd.ftCmd.position = static_cast<FTServo::u16>(config_->ftServo_.open_position);
    //             graspCmd.ftCmd.speed = TransferFTServoSpeed(msg->speed);
    //             break;
    //         case grasp_chassis_comm::OperationMsg::CLOSE:
    //             graspCmd.ftCmd.position = static_cast<FTServo::u16>(config_->ftServo_.close_position);
    //             graspCmd.ftCmd.speed = TransferFTServoSpeed(msg->speed);
    //             break;
    //         default:
    //             result = DispatchResult::INVALID_CMD;
    //             break;
    //         }
    //     }
    //     else {
    //         graspCmd.ftCmd.id = msg->id;
    //         switch(msg->operate.type) {
    //         case grasp_chassis_comm::OperationMsg::SPIN:
    //             graspCmd.ftCmd.position = TransferFTServoAngle(msg->angle, ftZeroPositions_.at(msg->id), ftServoZAxis_.at(msg->id));
    //             graspCmd.ftCmd.speed = TransferFTServoSpeed(msg->speed);
    //             break;
    //         default:
    //             result = DispatchResult::INVALID_CMD;
    //             break;
    //         }
    //     }
    // } else if (msg->manufacturer.name == grasp_chassis_comm::ManufacturerMsg::LZMOTOR) {
    //     result = DispatchResult::LZ_MOTOR_CMD;
    //     // Process LZMotor commands (not implemented yet)
    //     switch (msg->operate.type) {
    //     case grasp_chassis_comm::OperationMsg::SPIN:
    //         graspCmd.lzCmd.position = msg->angle;
    //         graspCmd.lzCmd.speed = TransferLZMotorSpeed(msg->speed);
    //         break;
    //     default:
    //         result = DispatchResult::INVALID_CMD;
    //         break;
    //     }
    // } else {
    //     result = DispatchResult::UNKNOWN_MANUFACTURER;
    // }
    // graspCmd.result = result;
    // return;
}

void GraspChassis::LZMotorSendThread() {
    ros::Rate loopRate(100); // 100 Hz
    lzMotor_->SetPositionControlModule();
    ros::Duration(1.0).sleep();
    lzMotor_->EnableMotor();
    ros::Duration(1.0).sleep();
    while(nh_.ok() && !threadInturrupt_) {
        // Perform sending operations here
        lzMotor_->PublishCANMessagePositionControl(lzMotorCmd_.position, lzMotorCmd_.speed);
        loopRate.sleep();
    }
}

void GraspChassis::LZMotorRecvThread() {
    ros::Rate loopRate(10); // hz
    while(nh_.ok() && !threadInturrupt_) {
        lzMotor_->SendMotorStatus();
        loopRate.sleep();
    }
}

}