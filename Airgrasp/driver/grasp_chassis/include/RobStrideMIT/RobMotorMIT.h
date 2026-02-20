#ifndef _RobMotorMIT_H_
#define _RobMotorMIT_H_

#include <ros/ros.h>
#include <tf2/utils.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <net/if.h>
#include <sys/ioctl.h>

namespace RobMotorMIT
{

constexpr double ANGLE_MAX = 12.57;
constexpr double ANGLE_MIN = -12.57;
constexpr double SPEED_MAX = 50.0;
constexpr double SPEED_MIN = -50.0;
constexpr double KP_MAX = 500.0;
constexpr double KP_MIN = 0.0;
constexpr double KD_MAX = 5.0;
constexpr double KD_MIN = 0.0;
constexpr double TORQUE_MAX = 5.5;
constexpr double TORQUE_MIN = -5.5;

class MotorCommand {
public:
    MotorCommand(const std::string& canFrame, const uint32_t& canID, const double& kp, const double& kd);
    ~MotorCommand() = default;

    int ConnetCan(const std::string& ifname);
    void PublishCANMessageTorqueControl(const double& angle, const double& speed);
    void SetPositionControlModule();
    void EnableMotor();
    void DisableMotor();
    void PublishCANMessagePositionControl(const double& angle, const double& speed);
    void SendMotorStatus();

private:
    std::array<uint8_t, 4> AngleTransform(const double& angle);
    std::array<uint8_t, 3> ConvertTo12Bit(const uint16_t& value);
    std::array<uint8_t, 3> SpeedTransform(const double& speed);
    std::array<uint8_t, 3> KpTransform(const double& kp);
    std::array<uint8_t, 3> KdTransform(const double& kd);
    std::array<uint8_t, 3> TorqueTransform(const double& torque);
    std::array<uint8_t, 16> Combine4BitData(const double& angle, const double& speed, const double& kp, const double& kd, const double& torque);
    // transfer bytes into nibbles
    std::array<uint8_t, 16> BytesToNibbles(const std::array<uint8_t, 8>& dataset);

private:
    bool isLittleEndian_ = false;
    std::string canFrame_ = "can0";
    uint32_t canID_ = 0x07F;
    double kp_ = 200;
    double kd_ = 2.5;
    double torque_ = 0.0;
    int socketID_ = 0;

};

}

#endif