// We currnetly use the STS steering gear

#ifndef _FT_SERVO_CONTROLLER_
#define _FT_SERVO_CONTROLLER_

#include <ros/ros.h>
#include <thread>
#include <condition_variable>
#include <mutex>
#include <tf2/utils.h>
#include <atomic>
#include <grasp_chassis_comm/FTServoAllFeedbackRawMsg.h>


#include "common.h"
#include "FTServoInterface/STS_interface.h"

namespace air_grasp_chassis {

struct ServoCommand {
    uint8_t id = 0;
    double positionRad = 0.0;
    double compensateAngleRad = 0.0;
    double speedRad = 0.0;
    bool sign = true;
    uint16_t zeroPosition = STSInterface::ZERO_POS;
    OperationType operation = OperationType::IDLE;
    WorkMode mode = WorkMode::IDLE_MODE;
};

class FTServoController {

public:
    FTServoController(const std::unordered_map<uint8_t, ServoCommand>& initialCommands, const ros::NodeHandle& node = ros::NodeHandle("~"), const int& baudRate = 115200,
                      const std::string& deviceName = "/dev/ttyUSB0");
    ~FTServoController();

    bool CloseTorque(uint8_t id);
    bool PositionCalibration(uint8_t id);
    bool SetPhase(uint8_t id, uint8_t phase);
    bool EPROMUnlock(uint8_t id, bool unlock);
    bool ChooseMode(uint8_t id, uint8_t mode);
    bool ReadPosition(uint8_t id, double& position);
    bool SetOpenLoopSpeed(uint8_t id, double speedRatio);
    bool SetCloseLoopSpeed(uint8_t id, double speedRad);
    void SetSingleServoPositionWithSpeed(uint8_t id, double positionRad, double speedRad, bool sign = true, uint16_t zeroPosition = STSInterface::ZERO_POS); // old interface

private:
    void LoadInitialCommands(const std::unordered_map<uint8_t, ServoCommand>& initialCommands);
    bool DetectServos(const double& baudRate, const std::string& deviceName, std::vector<int>& detectedIDs);
    void GetServoFeedback();

    // threads
    void CheckActivationThread();
    void SendThread();
    void RecvThread();

private:
    ThreadSafeMap<uint8_t, ServoCommand> initialServoCmdMap_;
    int baudRate_ = 115200;
    std::string deviceName_ = "/dev/ttyUSB0";
    bool servoActivated_ = false;
    std::shared_ptr<STSInterface> STSPtr_ = nullptr;
    ros::NodeHandle nh_{"~"};
    std::atomic<bool> threadInterrupt_{false};
    std::mutex mtx_;
    std::condition_variable cond_;

    std::thread checkActivationThread_;
    std::thread sendThread_;
    std::thread recvThread_;

    ros::Publisher servoFeedbackPub_;
    ThreadSafeMap<uint8_t, ServoCommand> servoCmdMap_;

};

}

#endif