#include "FTServoInterface/STS_bus.h"

namespace air_grasp_chassis {

STSServoBus::STSServoBus(int baudrate, const std::string& deviceName) {
    port_ = std::make_shared<STSPort>();
    if(false == port_->IsPortValid()) {
        if(port_->OpenPort(baudrate, deviceName.c_str())) {
            ROS_INFO("FTServo device: %s at baud rate: %d opened.", deviceName.c_str(), baudrate);
        } else {
            ROS_WARN("Cannot open FTServo device: %s at baud rate: %d", deviceName.c_str(), baudrate);
        }
    }

    busThread_ = std::thread(std::bind(&STSServoBus::BusThread, this));
    rxThread_ = std::thread(std::bind(&STSServoBus::RxThread, this));
}

STSServoBus::~STSServoBus() {
    running_.store(false);
    if(busThread_.joinable()) busThread_.join();
    if(rxThread_.joinable()) rxThread_.join();
    if(port_) port_->ClosePort();
}

std::vector<uint8_t> STSServoBus::BuildRequestFrame(const STSRequestFrame& requestFrame) {
    std::vector<uint8_t> frame;
    frame.push_back(requestFrame.header.PRE1);
    frame.push_back(requestFrame.header.PRE2);
    frame.push_back(requestFrame.header.id);
    frame.push_back(requestFrame.header.length);
    frame.push_back(static_cast<uint8_t>(requestFrame.instruction));
    frame.insert(frame.end(), requestFrame.parameter.begin(), requestFrame.parameter.end());
    // Calculate checksum
    uint8_t checksum = requestFrame.header.id + requestFrame.header.length + static_cast<uint8_t>(requestFrame.instruction);
    for(const auto& param : requestFrame.parameter) {
        checksum += param;
    }
    checksum = ~checksum;
    frame.push_back(checksum);
    return frame;
}

size_t STSServoBus::CalculateExpectedResponseLength(const OperationType& operate) const {
    switch(operate) {
        case OperationType::PING:
        case OperationType::WRITE_POSITION_WITH_SPEED:
        case OperationType::CLOSE_TORQUE:
        case OperationType::EPROM_UNLOCK:
        case OperationType::POSITION_CALIBRATION:
        case OperationType::MODE_SELECT:
        case OperationType::OPEN_LOOP_SPEED:
        case OperationType::CLOSE_LOOP_SPEED:
        // case OperationType::SET_PHASE:
            return 6; // header(2) + id(1) + length(1) + error(1) + checksum(1)
        case OperationType::READ_POSITION:
        case OperationType::READ_SPEED:
            return 8; // header(2) + id(1) + length(1) + error(1) + parameter(2) + checksum(1)
        default:
            ROS_WARN("Unknown instruction, default expected response length used.");
            return 6;
    }
}

bool STSServoBus::IsPortConnected(int baudRate, const char* serialPort) {
    return port_->IsPortConnected(baudRate, serialPort);
}

bool STSServoBus::OpenPort(int baudRate, const char* serialPort) {
    return port_->OpenPort(baudRate, serialPort);
}

void STSServoBus::ClosePort() {
    if(port_->IsPortValid()) port_->ClosePort();
}

void STSServoBus::SendRequest(const STSRequestFrame& requestFrame) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        requestQueue_.push(requestFrame);
    }
    if(!rxInProgress_.load()) {
        condVar_.notify_one();
    }
}

void STSServoBus::BusThread() {
    while(running_.load()) {
        std::unique_lock<std::mutex> lock(mutex_);
        condVar_.wait(lock, [this]() { return (!requestQueue_.empty() && !rxInProgress_.load()) || !running_.load(); });
        if(rxInProgress_.load() || requestQueue_.empty()) continue;
        if(!running_.load()) break;
        STSRequestFrame request = requestQueue_.front();
        requestQueue_.pop();
        rxInProgress_.store(true);
        currentOperation_.store(request.operation);
        auto sendFrame = BuildRequestFrame(request);
        rxExpectedLength_.store(CalculateExpectedResponseLength(request.operation));
        if(ROS_UNLIKELY(requestQueue_.size() > 10)) {
            ROS_WARN("Request queue size is too large: %zu, clearing queue to prevent overflow.", requestQueue_.size());
            std::lock_guard<std::mutex> clearLock(mutex_);
            std::queue<STSRequestFrame> empty;
            std::swap(requestQueue_, empty);
        }
        lock.unlock();
        port_->WriteData(sendFrame);
    }
}

STSResponseFrame STSServoBus::ParseResponseFrame(const std::vector<uint8_t>& frame, size_t length) const {
    STSResponseFrame response;
    if(frame.size() < length || length < 6) {
        ROS_ERROR("Response frame too short to parse.");
        return response;
    }
    response.header.PRE1 = frame[0];
    response.header.PRE2 = frame[1];
    response.header.id = frame[2];
    response.header.length = frame[3];
    response.error = frame[4];
    response.parameter.insert(response.parameter.end(), frame.begin() + 5, frame.end() - 1);
    response.checksum = frame.back();
    return response;
}

// 一次性事件回调注册
void STSServoBus::RegisterCallback(OperationType operation, uint8_t id, ResponseCallback callback) {
    std::lock_guard<std::mutex> lock(callbackMutex_);
   responseCallbacks_[{operation, id}] = std::move(callback);
}

void STSServoBus::UnRegisterCallback(OperationType operation, uint8_t id) {
    std::lock_guard<std::mutex> lock(callbackMutex_);
    auto it = responseCallbacks_.find({operation, id});
    if(it != responseCallbacks_.end()) {
        responseCallbacks_.erase(it);
    }
}

bool STSServoBus::FrameDispatcher(OperationType operation, const STSResponseFrame& responseFrame) {
    uint8_t id = responseFrame.header.id;
    CallbackKey key{operation, id};
    ResponseCallback cb;
    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        auto it = responseCallbacks_.find(key);
        if(it != responseCallbacks_.end()) {
            cb = std::move(it->second);
            responseCallbacks_.erase(it); // 一次性调用后删除
        }
    }
    if(cb) {
        cb(responseFrame);
        return true;
    }
    ROS_WARN("No callback registered for operation %d and ID %d", static_cast<uint8_t>(operation), id);
    return false;
}

void STSServoBus::RxThread() {
    while(running_.load()) {
        // Implementation of receiving and parsing response frames
        std::vector<uint8_t> response;
        bool success = port_->ReadData(STSFrameHeader(), rxExpectedLength_.load(), response);
        if(success) {
            lastSteadyTime_ =  std::chrono::steady_clock::now();
            notSteadyCount_ = 0;
            STSResponseFrame responseFrame = ParseResponseFrame(response, rxExpectedLength_.load());
            FrameDispatcher(currentOperation_.load(), responseFrame);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                rxInProgress_.store(false);
            }
            condVar_.notify_one();
        } else {
            std::unique_lock<std::mutex> lock(mutex_);
            auto now = std::chrono::steady_clock::now();
            if(false == requestQueue_.empty() && std::chrono::duration_cast<std::chrono::milliseconds>(now - lastSteadyTime_).count() > 100) {
                ROS_ERROR("FTServo communication not steady, clearing request queue.");
                std::queue<STSRequestFrame> empty;
                std::swap(requestQueue_, empty);
                rxInProgress_.store(false);
                lastSteadyTime_ = now;
                notSteadyCount_++;
                condVar_.notify_one();
            }
            lock.unlock();
            if(notSteadyCount_ > 5) {
                ROS_FATAL("\n\n\n"
                        "-------- FATAL WARNING --------\n"
                        "There is a serious problem with the FTServo communication.\n"
                        "Maybe you are sending invalid commands frequently.\n"
                        "Please check the connection!\n"
                        "Press Ctrl+C to exit the program.\n\n\n");
                ros::requestShutdown();
                return;
            }
        }
    }
}

void STSServoBus::OnReceiveTimeout(OperationType operation) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(rxInProgress_.load() && currentOperation_.load() == operation) {
        std::queue<STSRequestFrame> empty;
        std::swap(requestQueue_, empty);
        rxInProgress_.store(false);
        condVar_.notify_one();
    }
}

}