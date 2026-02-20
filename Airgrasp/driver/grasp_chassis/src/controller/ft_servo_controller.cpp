#include "controller/ft_servo_controller.h"

namespace air_grasp_chassis {

FTServoController::FTServoController(const std::unordered_map<uint8_t, ServoCommand>& initialCommands, const ros::NodeHandle& node, 
                                     const int& baudRate, const std::string& deviceName) {
    LoadInitialCommands(initialCommands);
    STSPtr_ = std::make_shared<STSInterface>(baudRate, deviceName);
    nh_ = node;
    baudRate_ = baudRate;
    deviceName_ = deviceName;
    // threads initialization should always be after all member variables are initialized
    checkActivationThread_ = std::thread(std::bind(&FTServoController::CheckActivationThread, this));
    // sendThread_ = std::thread(std::bind(&FTServoController::SendThread, this)); // TODO: old interface need to replace, now for debug only
    recvThread_ = std::thread(std::bind(&FTServoController::RecvThread, this));
    servoFeedbackPub_ = nh_.advertise<grasp_chassis_comm::FTServoAllFeedbackRawMsg>("ft_servo_feedback", 10, true);
}

FTServoController::~FTServoController() {
    threadInterrupt_.store(true);
    cond_.notify_all();
    if(checkActivationThread_.joinable()) checkActivationThread_.join();
    if(sendThread_.joinable()) sendThread_.join();
    if(recvThread_.joinable()) recvThread_.join();
    if(STSPtr_) STSPtr_->ClosePort();
}

void FTServoController::LoadInitialCommands(const std::unordered_map<uint8_t, ServoCommand>& initialCommands) {
    for(const auto& kv : initialCommands) {
        initialServoCmdMap_.insert(kv.first, kv.second);
    }
}

bool FTServoController::DetectServos(const double& baudRate, const std::string& deviceName, std::vector<int>& detectedIDs) {
    detectedIDs.clear();
    bool isSerialOpen = STSPtr_->CheckPortConnection(baudRate, deviceName.c_str());
    // ROS_INFO("FTServo serial port connected: %s", isSerialOpen ? "true" : "false");
    if(false == isSerialOpen) {
        if(STSPtr_->OpenPort(baudRate, deviceName.c_str())) {
            ROS_INFO("FTServo device: %s at baud rate: %f opened.", deviceName.c_str(), baudRate);
        } else {
            ROS_WARN("Cannot open FTServo device: %s at baud rate: %f", deviceName.c_str(), baudRate);
            return false;
        }
    }

    for(int i = 1; i < 2; ++i) {
        bool pingResult = STSPtr_->Ping(i) > 0 ? true : false;
        if(pingResult) {
            detectedIDs.emplace_back(i);
            ROS_INFO("FTServo detected with ID: %d", i);
        } else {
            ROS_WARN("No FTServo response for ID: %d", i);
        }
        // else break; // add this to boost detect processing
    }
    if(detectedIDs.empty()) {
        ROS_WARN("No FTServos detected.");
        return false;
    }
    ROS_INFO("Detected %zu of 10 FTServos.", detectedIDs.size());
    return true;
}

bool FTServoController::CloseTorque(uint8_t id) {
    return STSPtr_->CloseTorque(id);
}

bool FTServoController::PositionCalibration(uint8_t id) {
    return STSPtr_->PositionCalibration(id);
}

bool FTServoController::SetPhase(uint8_t id, uint8_t phase) {
    return STSPtr_->SetPhase(id, phase);
}

bool FTServoController::EPROMUnlock(uint8_t id, bool unlock) {
    return STSPtr_->EPROMUnlock(id, unlock);
}

bool FTServoController::ChooseMode(uint8_t id, uint8_t mode) {
    servoCmdMap_.update(id, [mode](ServoCommand& cmd) {
        cmd.mode = static_cast<WorkMode>(mode);
    });
    return STSPtr_->ChooseMode(id, mode);
}

bool FTServoController::ReadPosition(uint8_t id, double& position) {
    return STSPtr_->ReadPosition(id, position);
}

bool FTServoController::SetOpenLoopSpeed(uint8_t id, double speedRatio) {
    return STSPtr_->OpenLoopSpeed(id, speedRatio);
}

bool FTServoController::SetCloseLoopSpeed(uint8_t id, double speedRad) {
    return STSPtr_->CloseLoopSpeed(id, speedRad);
}

void FTServoController::GetServoFeedback() {
    grasp_chassis_comm::FTServoAllFeedbackRawMsg feedbackMsg;
    feedbackMsg.header.stamp = ros::Time::now();
    auto servoCmdMap = servoCmdMap_.snapshot();
    for(auto& kv : servoCmdMap) {
        double position = 0.0;
        double speed = 0.0;
        bool readPositionResult = STSPtr_->ReadPosition(kv.first, position);
        if(kv.second.mode == WorkMode::OPEN_PWM_MODE || kv.second.mode == WorkMode::SPEED_MODE)
            position += kv.second.compensateAngleRad;
        bool readSpeedResult = STSPtr_->ReadSpeed(kv.first, speed);
        // ROS_INFO("FTServo ID: %d Position: %.2f Speed: %.2f", id, position, speed);
        if(readPositionResult && readSpeedResult) {
            grasp_chassis_comm::FTServoFeedbackRawMsg servoFeedback;
            servoFeedback.id = kv.first;
            servoFeedback.position = tf2NormalizeAngle(position);
            servoFeedback.speed = speed;
            feedbackMsg.servos.push_back(servoFeedback);
        } else {
            ROS_WARN("Failed to read feedback from FTServo ID: %d", kv.first);
        }
    }
    servoFeedbackPub_.publish(feedbackMsg);
}

void FTServoController::CheckActivationThread() {
    ros::Rate loopRate(1); // 1 Hz
    while(nh_.ok() && !threadInterrupt_.load()) {
        std::vector<int> detectedIDs;
        bool detected = DetectServos(baudRate_, deviceName_, detectedIDs);
        if(servoCmdMap_.size() == detectedIDs.size() && detected) {
            ROS_INFO("FTServo already activated.");
            loopRate.sleep();
            continue;
        }
        std::unique_lock<std::mutex> lock(mtx_);
        bool beforeServoActivated = servoActivated_;
        servoActivated_ = detected;
        servoCmdMap_.clear();
        for(auto id : detectedIDs) {
            ServoCommand cmd;
            cmd.id = id;
            cmd.compensateAngleRad = initialServoCmdMap_.get(id, cmd) ? cmd.compensateAngleRad : 0.0;
            servoCmdMap_.insert(id, cmd);
        }
        lock.unlock();
        if(!beforeServoActivated && detected) cond_.notify_all();
        if(!detected) ROS_WARN_THROTTLE(5.0, "FTServo is not activated will keep trying to activate...");
        loopRate.sleep();
    }
    std::unique_lock<std::mutex> lock(mtx_);
    cond_.notify_all();
    lock.unlock();
}

// old interface need to replace
void FTServoController::SendThread() {
    ros::Rate loopRate(45); // hz
    while(nh_.ok() && !threadInterrupt_.load()) {
        std::unique_lock<std::mutex> lock(mtx_);
        if(!servoActivated_) {
            ROS_WARN("FTServo is not activated, sending thread waiting for activation...");
            cond_.wait(lock, [this]{ return servoActivated_ || threadInterrupt_.load(); });
            if(threadInterrupt_.load()) break;
            ROS_INFO("FTServo activated, resuming sending thread.");
        }
        lock.unlock();
        // STSPtr_->OpenLoopSpeed(2, -0.5);
        // STSPtr_->CloseLoopSpeed(2, 3.0);
        loopRate.sleep();
    }
}

void FTServoController::RecvThread() {
    ros::Rate loopRate(45); // hz
    while(nh_.ok() && !threadInterrupt_.load()) {

        std::unique_lock<std::mutex> lock(mtx_);
        if(!servoActivated_) {
            ROS_WARN("FTServo is not activated, receiving thread waiting for activation...");
            cond_.wait(lock, [this]{ return servoActivated_ || threadInterrupt_.load(); });
            if(threadInterrupt_.load()) break;
            ROS_INFO("FTServo activated, resuming receiving thread.");
        }
        lock.unlock();

        GetServoFeedback();
        loopRate.sleep();
    }
}

}