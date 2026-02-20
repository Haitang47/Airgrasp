#ifndef _STS_INTERFACE_H_
#define _STS_INTERFACE_H_

#include <math.h>
#include <memory>
#include <chrono>
#include <future>

#include "FTServoInterface/STS_context.h"
#include "FTServoInterface/STS_send.h"
#include "FTServoInterface/STS_receive.h"
#include "FTServoInterface/STS_bus.h"

namespace air_grasp_chassis {

class STSInterface {

public:
    static constexpr uint16_t MAX_POS = 4095;
    static constexpr uint16_t ZERO_POS = 2048;
    static constexpr double SPEED_RES_RPM = 0.0146;
    static constexpr uint16_t SPEED_MAG_MAX = 0x7FFF;
    
public:
    STSInterface(int baudrate = 115200, const std::string& deviceName = "/dev/ttyUSB0"); 
    ~STSInterface() = default;
    
    bool CheckPortConnection(int baudrate, const std::string& deviceName);
    bool OpenPort(int baudrate, const std::string& deviceName);
    void ClosePort();
    bool Ping(uint8_t id);
    bool ReadPosition(uint8_t id, double& position);
    bool ReadSpeed(uint8_t id, double& speed);
    bool WritePositionWithSpeed(uint8_t id, double positionRad, double speedRpm, bool sign = true, uint16_t zeroPosition = ZERO_POS);
    bool CloseTorque(uint8_t id);
    bool PositionCalibration(uint8_t id);
    bool EPROMUnlock(uint8_t id, bool unlock);
    bool SetPhase(uint8_t id, uint8_t phase);
    bool ChooseMode(uint8_t id, uint8_t mode);
    bool OpenLoopSpeed(uint8_t id, double speedRatio); // speedRatio: -1.0 ~ 1.0
    bool CloseLoopSpeed(uint8_t id, double speedRad); // speed in rad/s

private:
    double NormalizeAngle(const double rad) const;
    uint16_t TrasnferAngle(const double& rad, bool sign, const uint16_t& zeroPosition);
    uint16_t TransferSpeed(const double& rpm);
    uint16_t TransferSpeedRpm(double rpm);
    uint16_t TransferSpeedRadps(double radps);
    uint16_t TransferOpenPWMSpeed(double ratio);
    double RecoverAngle(uint16_t angle, bool sign = true, uint16_t zeroPosition = ZERO_POS) const;
    double RecoverSpeed(uint16_t speed) const;
    double RecoverSpeedRpm(uint16_t raw) const;
    double RecoverSpeedRadps(uint16_t raw) const;
    uint16_t CombineTwoBytes(uint8_t lowByte, uint8_t highByte, bool isLittleEndian = true) const;

private:
    std::shared_ptr<STSServoSend> sender_;
    std::shared_ptr<STSServoReceive> receiver_;
    std::shared_ptr<STSServoBus> bus_;
};


}

#endif