#ifndef _GRASP_CHASSIS_H_
#define _GRASP_CHASSIS_H_

#include <ros/ros.h>
#include <thread>
#include <string.h>
#include <mutex>
#include <condition_variable>
#include <grasp_chassis_comm/GraspCmdMsg.h>
#include <tf2/utils.h>
#include <unordered_map>
#include <grasp_chassis_comm/FTServoAllFeedbackRawMsg.h>
#include <grasp_chassis_comm/SetServoPhaseSrv.h>
#include <grasp_chassis_comm/GraspPIDCmdMsg.h>
#include <grasp_chassis_comm/GraspSpeedCmdMsg.h>

#include "grasp_config.h"
#include "grasp_chassis_service.h"
#include "grasp_pid.h"
#include "FTServo/SCSCL.h"
#include "RobStride/motor_config.h"
#include "RobStrideMIT/RobMotorMIT.h"

namespace air_grasp_chassis
{

struct FTServoCMD {
    FTServo::u8 id = 0;
    FTServo::u16 position = 0;
    FTServo::u16 speed = 0;
};

struct LZMotorCMD {
    double position = 0.0;
    double speed = 0.0;
};

enum class DispatchResult : int {
    INVALID_CMD = 0,
    FT_SERVO_CMD,
    LZ_MOTOR_CMD,
    UNKNOWN_MANUFACTURER    
};

struct GraspCMD {
    FTServoCMD ftCmd;
    LZMotorCMD lzCmd;
    DispatchResult result = DispatchResult::INVALID_CMD;
};

class GraspChassis {
public:
    GraspChassis() = default;
    ~GraspChassis();

    void Initialize();

private:

    void ServoPIDControlThread();
    void ServoFeedbackCallback(const grasp_chassis_comm::FTServoAllFeedbackRawMsg::ConstPtr& msg);

    // LZ motors
    double TransferLZMotorSpeed(const grasp_chassis_comm::SpeedLevelMsg& level);
    void LZMotorSendThread();
    void LZMotorRecvThread();

    // new interfaces
    void GraspPIDCmdCallback(const grasp_chassis_comm::GraspPIDCmdMsg::ConstPtr& msg);
    void GraspSpeedCmdCallback(const grasp_chassis_comm::GraspSpeedCmdMsg::ConstPtr& msg);
    
    // main interface -- old interfaces
    void GraspCmdCallback(const grasp_chassis_comm::GraspCmdMsg::ConstPtr& msg);
    void DispatchGraspCmd(const grasp_chassis_comm::GraspCmdMsg::ConstPtr& msg, GraspCMD& graspCmd);

private:
    ros::NodeHandle nh_{"~"};
    bool initialize_ = false;
    std::shared_ptr<GraspChassisConfig> config_;
    std::shared_ptr<FTServoController> ftServoController_ = nullptr;
    std::shared_ptr<GraspChassisService> service_ = nullptr;

    // ======= FT Servo related =======
    std::unordered_map<int, std::unique_ptr<VelocityCommandPID>> ftServoPIDMap_;
    std::unordered_map<int, std::unique_ptr<VelocityToRatioPID>> ftServoRatioPIDMap_;
    std::thread servoPIDControlThread_;
    std::atomic<bool> onDestruction_{false};
    ros::Subscriber servoRawMsgSub_;


    // ======= PID related =======
    ros::Subscriber graspPIDCmdSub_;

    // ======= Speed related =======
    ros::Subscriber graspSpeedCmdSub_;
    std::atomic<double> graspSpeed_{0.0};

    // ======= LZ Motor related =======

    bool isLZMotorOpened_ = false; // TODO: 这里要写一下不能打开LZMotor的情况
    // thread protection
    bool threadInturrupt_ = false;
    std::condition_variable lzMotorSendThreadCond_, 
                            lzMotorRecvThreadCond_;
    // threads
    std::thread* lzMotorSendThread_ = nullptr;
    std::thread* lzMotorRecvThread_ = nullptr;
    // objects for FTServo and LZMotor
    std::shared_ptr<RobMotorMIT::MotorCommand> lzMotor_ = nullptr;
    // command
    std::vector<FTServoCMD> ftServoCmds_;
    LZMotorCMD lzMotorCmd_;
    ros::Subscriber graspCmdSub_;

};


}


#endif