#ifndef _STS_BUS_H_
#define _STS_BUS_H_

#include <functional>
#include <thread>
#include <ros/ros.h>
#include <queue>
#include <condition_variable>
#include <mutex>
#include <unordered_map>

#include "FTServoInterface/STS_context.h"
#include "FTServoInterface/STS_port.h"

namespace air_grasp_chassis {

struct CallbackKey {
    OperationType operation;
    uint8_t id;
    bool operator==(const CallbackKey& other) const {
        return operation == other.operation && id == other.id;
    }
};

struct CallbackKeyHasher {
    std::size_t operator()(const CallbackKey& key) const noexcept {
        std::size_t h1 = std::hash<uint8_t>()(key.id);
        std::size_t h2 = std::hash<uint8_t>()(static_cast<uint8_t>(key.operation));
        return h1 ^ (h2 + 0x9e3779b9 + (h1 << 6) + (h1 >> 2));  // 经典hash_combine
    }
};

class STSServoBus {
public:
    STSServoBus(int baudrate = 115200, const std::string& deviceName = "/dev/ttyUSB0");
    ~STSServoBus();

    bool IsPortConnected(int baudRate, const char* serialPort);
    bool OpenPort(int baudRate, const char* serialPort);
    void ClosePort();
    void SendRequest(const STSRequestFrame& requestFrame);
    // 定义一个类型，传入的参数位STSREsponseFrame，无返回值
    using ResponseCallback = std::function<void(const STSResponseFrame&)>;
    void RegisterCallback(OperationType operation, uint8_t id, ResponseCallback callback);
    void UnRegisterCallback(OperationType operation, uint8_t id);
    void OnReceiveTimeout(OperationType operation);


private:
    std::vector<uint8_t> BuildRequestFrame(const STSRequestFrame& requestFrame);
    size_t CalculateExpectedResponseLength(const OperationType& operate) const;
    STSResponseFrame ParseResponseFrame(const std::vector<uint8_t>& frame, size_t length) const;
    bool FrameDispatcher(OperationType operation, const STSResponseFrame& responseFrame);
    void BusThread();
    void RxThread();

private:
    std::shared_ptr<STSPort> port_;
    std::queue<STSRequestFrame> requestQueue_;
    std::atomic<bool> running_{true};
    std::thread busThread_;
    std::mutex mutex_;
    std::condition_variable condVar_;
    std::atomic<size_t> rxExpectedLength_{0};
    std::atomic<bool> rxInProgress_{false};
    std::thread rxThread_;
    std::atomic<OperationType> currentOperation_{OperationType::IDLE};
    std::mutex callbackMutex_;
    std::unordered_map<CallbackKey, ResponseCallback, CallbackKeyHasher> responseCallbacks_;
    std::chrono::steady_clock::time_point lastSteadyTime_ = std::chrono::steady_clock::now();
    uint8_t notSteadyCount_ = 0;

};

}

#endif