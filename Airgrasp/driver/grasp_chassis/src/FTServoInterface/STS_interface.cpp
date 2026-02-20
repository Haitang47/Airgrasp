#include "FTServoInterface/STS_interface.h"
using namespace std::chrono_literals;

namespace air_grasp_chassis {

STSInterface::STSInterface(int baudrate, const std::string& deviceName) {
    sender_ = std::make_shared<STSServoSend>();
    receiver_ =  std::make_shared<STSServoReceive>();
    bus_ = std::make_shared<STSServoBus>(baudrate, deviceName);
}

double STSInterface::NormalizeAngle(const double rad) const {
    double angle = std::fmod(rad, 2 * M_PI);
    if (angle > M_PI) angle -= 2 * M_PI;
    if (angle < -M_PI) angle += 2 * M_PI;
    return angle;
}

uint16_t STSInterface::TrasnferAngle(const double& rad, bool sign, const uint16_t& zeroPosition) {
    double signedAngle = sign ? rad : -rad;
    double normalizedAngle = NormalizeAngle(signedAngle);
    double angleMessage = normalizedAngle * 180 / M_PI * (MAX_POS + 1) / 360 + zeroPosition;
    if(angleMessage <= 1e-6) angleMessage = 0;
    return static_cast<uint16_t>(angleMessage);
}

double STSInterface::RecoverAngle(uint16_t angle, bool sign, uint16_t zeroPosition) const {
    double angleInDegrees = (static_cast<double>(angle) - static_cast<double>(zeroPosition)) * 360.0 / (MAX_POS + 1);
    double angleInRadians = angleInDegrees * M_PI / 180.0;
    return NormalizeAngle(sign ? angleInRadians : -angleInRadians);
}

uint16_t STSInterface::TransferSpeed(const double& rpm) {
    return static_cast<uint16_t>(rpm * (MAX_POS + 1) / 60);
}

uint16_t STSInterface::TransferSpeedRpm(double rpm) {
    bool reverse = (rpm < 0.0);
    double mag_rpm = std::fabs(rpm);
    // 计算 15bit 幅值
    double raw = mag_rpm / SPEED_RES_RPM;
    if(raw > SPEED_MAG_MAX) raw = SPEED_MAG_MAX;
    uint16_t mag = static_cast<uint16_t>(std::round(raw)) & SPEED_MAG_MAX;
    // 组装：BIT15 = 方向位，BIT0~14 = 幅值
    uint16_t value = mag;
    if(reverse) {
        value |= 0x8000;// 置位 BIT15
    }
    return value;
}

uint16_t STSInterface::TransferSpeedRadps(double radps) {
    double rpm = radps * 60.0 / (2.0 * M_PI);
    return TransferSpeedRpm(rpm);
}

uint16_t STSInterface::TransferOpenPWMSpeed(double ratio) {
    if (ratio > 1.0)  ratio = 1.0;
    if (ratio < -1.0) ratio = -1.0;

    bool reverse = (ratio < 0.0);
    double duty  = std::abs(ratio);
    uint16_t mag = static_cast<uint16_t>(duty * 1000.0 + 0.5);
    if (reverse)
        mag |= (1u << 10); // BIT10
    return mag;
}

double STSInterface::RecoverSpeedRpm(uint16_t raw) const {
    // BIT15 = 方向位
    bool reverse = (raw & 0x8000) != 0;
    // BIT0~14 = 速度幅值
    uint16_t mag = raw & 0x7FFF;
    // LSB -> RPM
    double rpm = static_cast<double>(mag) * SPEED_RES_RPM;
    // 方向：反向则为负
    return reverse ? -rpm : rpm;
}

double STSInterface::RecoverSpeedRadps(uint16_t raw) const {
    double rpm = RecoverSpeedRpm(raw);
    double radps = rpm * (2.0 * M_PI) / 60.0;
    return radps;
}

double STSInterface::RecoverSpeed(uint16_t value) const {
    return static_cast<double>(value) * 60.0 / (MAX_POS + 1);
}

uint16_t STSInterface::CombineTwoBytes(uint8_t lowByte, uint8_t highByte, bool isLittleEndian) const {
    if (isLittleEndian) {
        return static_cast<uint16_t>(lowByte) | (static_cast<uint16_t>(highByte) << 8);
    } else {
        return static_cast<uint16_t>(highByte) | (static_cast<uint16_t>(lowByte) << 8);
    }
}

bool STSInterface::CheckPortConnection(int baudrate, const std::string& deviceName) {
    return bus_->IsPortConnected(baudrate, deviceName.c_str());
}

bool STSInterface::OpenPort(int baudrate, const std::string& deviceName) {
    return bus_->OpenPort(baudrate, deviceName.c_str());
}

void STSInterface::ClosePort() {
    bus_->ClosePort();
}

bool STSInterface::Ping(uint8_t id) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();    
    bus_->RegisterCallback(OperationType::PING, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    auto request = sender_->Ping(id);
    bus_->SendRequest(request);
    if(future.wait_for(10ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Ping Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::PING);
    bus_->UnRegisterCallback(OperationType::PING, id);
    // ROS_WARN("FTServo Ping Timeout for ID: %d", id);
    return false;
}

bool STSInterface::ReadPosition(uint8_t id, double& position) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::READ_POSITION, id, [this, &promise, &position](const STSResponseFrame& responseFrame) {
        std::vector<uint8_t> rawPosition;
        bool result = receiver_->ReadPosition(responseFrame, rawPosition);
        if(result && rawPosition.size() == 2) {
            auto combinedPosition = CombineTwoBytes(rawPosition[0], rawPosition[1]);
            position = RecoverAngle(combinedPosition);
        }
        promise->set_value(result);
    });

    auto request = sender_->ReadPosition(id);
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Read Position Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::READ_POSITION);
    bus_->UnRegisterCallback(OperationType::READ_POSITION, id);
    // ROS_WARN("FTServo Read Position Timeout for ID: %d", id);
    return false;
}

bool STSInterface::ReadSpeed(uint8_t id, double& speed) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::READ_SPEED, id, [this, &promise, &speed](const STSResponseFrame& responseFrame) {
        std::vector<uint8_t> rawSpeed;
        bool result = receiver_->ReadSpeed(responseFrame, rawSpeed);
        if(result && rawSpeed.size() == 2) {
            auto combinedSpeed = CombineTwoBytes(rawSpeed[0], rawSpeed[1]);
            speed = RecoverSpeedRadps(combinedSpeed);
        }
        promise->set_value(result);
    });

    auto request = sender_->ReadSpeed(id);
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Read Speed Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::READ_SPEED);
    bus_->UnRegisterCallback(OperationType::READ_SPEED, id);
    // ROS_WARN("FTServo Read Speed Timeout for ID: %d", id);
    return false;
}

bool STSInterface::WritePositionWithSpeed(uint8_t id, double positionRad, double speedRpm, bool sign, uint16_t zeroPosition) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::WRITE_POSITION_WITH_SPEED, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    uint16_t position = TrasnferAngle(positionRad, sign, zeroPosition);
    uint16_t speed = TransferSpeed(speedRpm);
    auto request = sender_->WritePositionWithSpeed(id, position, speed);
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Write Position With Speed Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::WRITE_POSITION_WITH_SPEED);
    bus_->UnRegisterCallback(OperationType::WRITE_POSITION_WITH_SPEED, id);
    // ROS_WARN("FTServo Write Position With Speed Timeout for ID: %d", id);
    return false;
}

bool STSInterface::CloseTorque(uint8_t id) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::CLOSE_TORQUE, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    auto request = sender_->CloseTorque(id);
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Close Torque Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::CLOSE_TORQUE);
    bus_->UnRegisterCallback(OperationType::CLOSE_TORQUE, id);
    // ROS_WARN("FTServo Close Torque Timeout for ID: %d", id);
    return false;
}

bool STSInterface::PositionCalibration(uint8_t id) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::POSITION_CALIBRATION, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    auto request = sender_->PositionCalibration(id);
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Position Calibration Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::POSITION_CALIBRATION);
    bus_->UnRegisterCallback(OperationType::POSITION_CALIBRATION, id);
    // ROS_WARN("FTServo Position Calibration Timeout for ID: %d", id);
    return false;
}

bool STSInterface::EPROMUnlock(uint8_t id, bool unlock) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::EPROM_UNLOCK, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    auto request = sender_->EPROMUnlock(id, unlock);
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo EPROM Unlock Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::EPROM_UNLOCK);
    bus_->UnRegisterCallback(OperationType::EPROM_UNLOCK, id);
    // ROS_WARN("FTServo EPROM Unlock Timeout for ID: %d", id);
    return false;
}

bool STSInterface::SetPhase(uint8_t id, uint8_t phase) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::SET_PHASE, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    auto request = sender_->SetPhase(id, phase);
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Set Phase Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::SET_PHASE);
    bus_->UnRegisterCallback(OperationType::SET_PHASE, id);
    // ROS_WARN("FTServo Set Phase Timeout for ID: %d", id);
    return false;
}

bool STSInterface::ChooseMode(uint8_t id, uint8_t mode) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::MODE_SELECT, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    auto request = sender_->ChooseMode(id, mode);
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Choose Mode Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::MODE_SELECT);
    bus_->UnRegisterCallback(OperationType::MODE_SELECT, id);
    // ROS_WARN("FTServo Choose Mode Timeout for ID: %d", id);
    return false;
}

bool STSInterface::OpenLoopSpeed(uint8_t id, double speedRatio) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::OPEN_LOOP_SPEED, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    uint16_t speed = TransferOpenPWMSpeed(speedRatio);
    auto request = sender_->OpenLoopSpeed(id, static_cast<int16_t>(speed));
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Open Loop Speed Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::OPEN_LOOP_SPEED);
    bus_->UnRegisterCallback(OperationType::OPEN_LOOP_SPEED, id);
    // ROS_WARN("FTServo Open Loop Speed Timeout for ID: %d", id);
    return false;
}

bool STSInterface::CloseLoopSpeed(uint8_t id, double speedRad) {
    auto promise = std::make_shared<std::promise<bool>>();
    auto future = promise->get_future();
    bus_->RegisterCallback(OperationType::CLOSE_LOOP_SPEED, id, [this, &promise](const STSResponseFrame& responseFrame) {
        bool result = receiver_->DefaultParse(responseFrame);
        promise->set_value(result);
    });

    uint16_t speed = TransferSpeedRadps(speedRad);
    auto request = sender_->CloseLoopSpeed(id, static_cast<int16_t>(speed));
    bus_->SendRequest(request);
    if(future.wait_for(20ms) == std::future_status::ready) {
        bool ok = future.get();
        // ROS_INFO("FTServo Close Loop Speed Completed for ID: %d %s", id, ok ? "Success" : "Fail");
        return ok;
    }
    bus_->OnReceiveTimeout(OperationType::CLOSE_LOOP_SPEED);
    bus_->UnRegisterCallback(OperationType::CLOSE_LOOP_SPEED, id);
    // ROS_WARN("FTServo Close Loop Speed Timeout for ID: %d", id);
    return false;
}


}