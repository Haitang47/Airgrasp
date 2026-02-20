#include "RobStrideMIT/RobMotorMIT.h"

namespace RobMotorMIT
{
    MotorCommand::MotorCommand(const std::string& canFrame, const uint32_t& canID, const double& kp, const double& kd) {
        canFrame_ = canFrame;
        canID_ = canID;
        kp_ = kp;
        kd_ = kd;
    }

    int MotorCommand::ConnetCan(const std::string& ifname) {
        int sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if(sock < 0)  {
            ROS_WARN("Cannot creat socket with can %s", ifname.c_str());
            return -1;
        }
        struct ifreq ifr;
        std::strcpy(ifr.ifr_name, ifname.c_str());
        if(ioctl(sock, SIOCGIFINDEX, &ifr) < 0) {
            ROS_WARN("IO ctrl error");
            close(sock);
            return -1;
        }
        struct sockaddr_can addr;
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            ROS_ERROR("Bind API error");
            close(sock);
            return -1;
        }
        socketID_ = sock;
        ROS_INFO("Successfully connect to %s", ifname.c_str());
        return sock;
    }

    void MotorCommand::PublishCANMessageTorqueControl(const double& angle, const double& speed) {
        struct can_frame frame;
        frame.can_id = canID_;
        frame.can_dlc = 8;
        // change angle by z_axis
        std::array<uint8_t, 16> rawValue = Combine4BitData(angle, speed, kp_, kd_, torque_); // right hand rule
        for(size_t i = 0; i < 8; ++i) {
            uint8_t high = rawValue.at(2 * i) & 0x0F;
            uint8_t low = rawValue.at(2 * i + 1) & 0x0F;
            frame.data[i] = (high << 4) | low;
        }
        // if size is not same, the should be fail
        write(socketID_, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame);
        std::stringstream ss;
        ss << "original data: " << angle << " " << speed << " " << kp_ << " " << kd_ << " " << torque_ << " published data: ";
        for(auto data : frame.data) {
            ss << std::hex << std::uppercase << static_cast<int>(data);
        }
        ROS_INFO_STREAM(ss.str());
    }

    void MotorCommand::SetPositionControlModule() {
        struct can_frame frame = {
            .can_id  = canID_,
            .can_dlc = 8,
            .data    = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0xFC}
        };
        write(socketID_, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame);
    }

    void MotorCommand::PublishCANMessagePositionControl(const double& angle, const double& speed) {
        // change angle by z_axis
        float referenceAngle = tf2NormalizeAngle(angle);
        float referenceSpeed = speed;
        uint8_t angleData[4];
        memcpy(angleData, &referenceAngle, 4);
        uint8_t speedData[4];
        memcpy(speedData, &referenceSpeed, 4);
        struct can_frame frame;
        frame.can_id = 0x100 | canID_;
        frame.can_dlc = 8;
        for(size_t i = 0; i < 4; ++i) {
            frame.data[i] = angleData[i];
            frame.data[i + 4] = speedData[i];
        }
        write(socketID_, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame);
    }

    void MotorCommand::EnableMotor() {
        struct can_frame frame = {
            .can_id  = canID_,
            .can_dlc = 8,
            .data    = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC}
        };
        write(socketID_, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame);
    }

    void MotorCommand::DisableMotor() {
        struct can_frame frame = {
            .can_id  = canID_,
            .can_dlc = 8,
            .data    = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD}
        };
        write(socketID_, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame);        
    }

    std::array<uint8_t, 4> MotorCommand::AngleTransform(const double& angle) {
        double scale = 65535.0 / (ANGLE_MAX - ANGLE_MIN);
        double normalizedAngle = tf2NormalizeAngle(angle);
        uint16_t value = static_cast<uint16_t>((normalizedAngle - ANGLE_MIN) * scale);
        std::array<uint8_t, 4> result;
        if(isLittleEndian_) {
            result = {static_cast<uint8_t>(value & 0x0F),
                                            static_cast<uint8_t>((value >> 4) & 0x0F),
                                            static_cast<uint8_t>((value >> 8) & 0x0F),
                                            static_cast<uint8_t>((value >> 12) & 0x0F)};
        } else {
            result = {static_cast<uint8_t>((value >> 12)& 0x0F),
                                            static_cast<uint8_t>((value >> 8) & 0x0F),
                                            static_cast<uint8_t>((value >> 4) & 0x0F),
                                            static_cast<uint8_t>((value >> 0) & 0x0F)};
        }
        // ROS_INFO_STREAM("Angle value: " << angle << " -> " << value
        //                          << " result: " << std::hex << std::uppercase
        //                          << static_cast<int>(result[0])
        //                          << static_cast<int>(result[1])
        //                          << static_cast<int>(result[2])
        //                          << static_cast<int>(result[3]));
        return result;
    }

    std::array<uint8_t, 3> MotorCommand::ConvertTo12Bit(const uint16_t& value) {
        if(isLittleEndian_) {
            return {static_cast<uint8_t>(value & 0x0F),
                    static_cast<uint8_t>((value >> 4) & 0x0F),
                    static_cast<uint8_t>((value >> 8) & 0x0F)};
        } else {
            return {static_cast<uint8_t>((value >> 8) & 0x0F),
                    static_cast<uint8_t>((value >> 4) & 0x0F),
                    static_cast<uint8_t>(value & 0x0F)};
        }
    }

    std::array<uint8_t, 3> MotorCommand::SpeedTransform(const double& speed) {
        double scale = 4095.0 / (SPEED_MAX - SPEED_MIN);
        double referenceSpeed = speed;
        if(referenceSpeed > SPEED_MAX) referenceSpeed = SPEED_MAX;
        if(referenceSpeed < SPEED_MIN) referenceSpeed = SPEED_MIN;
        uint16_t value = static_cast<uint16_t>((referenceSpeed - SPEED_MIN) * scale);
        std::array<uint8_t, 3> result = ConvertTo12Bit(value);
        // ROS_INFO_STREAM("Speed value: " << speed << " -> " << value
        //                  << " result: " << std::hex << std::uppercase
        //                  << static_cast<int>(result[0])
        //                  << static_cast<int>(result[1])
        //                  << static_cast<int>(result[2]));
        return result;
    }

    std::array<uint8_t, 3> MotorCommand::KpTransform(const double& kp) {
        double scale = 4095.0 / (KP_MAX - KP_MIN);
        double referenceKp = kp;
        if(referenceKp > KP_MAX) referenceKp = KP_MAX;
        if(referenceKp < KP_MIN) referenceKp = KP_MIN;
        uint16_t value = static_cast<uint16_t>((referenceKp - KP_MIN) * scale);
        std::array<uint8_t, 3> result = ConvertTo12Bit(value);
        // ROS_INFO_STREAM("Kp value: " << kp << " -> " << value
        //                 << " result: " << std::hex << std::uppercase
        //                 << static_cast<int>(result[0])
        //                 << static_cast<int>(result[1])
        //                 << static_cast<int>(result[2]));
        return result;
    }

    std::array<uint8_t, 3> MotorCommand::KdTransform(const double& kd) {
        double scale = 4095.0 / (KD_MAX - KD_MIN);
        double referenceKd = kd;
        if(referenceKd > KD_MAX) referenceKd = KD_MAX;
        if(referenceKd < KD_MIN) referenceKd = KD_MIN;
        uint16_t value = static_cast<uint16_t>((referenceKd - KD_MIN) * scale);
        std::array<uint8_t, 3> result = ConvertTo12Bit(value);
        // ROS_INFO_STREAM("Kd value: " << kd << " -> " << value
        //                 << " result: " << std::hex << std::uppercase
        //                 << static_cast<int>(result[0])
        //                 << static_cast<int>(result[1])
        //                 << static_cast<int>(result[2]));
        return result;
    }

    std::array<uint8_t, 3> MotorCommand::TorqueTransform(const double& torque) {
        double scale = 4095.0 / (TORQUE_MAX - TORQUE_MIN);
        double referenceTorque = torque;
        if(referenceTorque > TORQUE_MAX) referenceTorque = TORQUE_MAX;
        if(referenceTorque < TORQUE_MIN) referenceTorque = TORQUE_MIN;
        uint16_t value = static_cast<uint16_t>((referenceTorque - TORQUE_MIN) * scale);
        std::array<uint8_t, 3> result = ConvertTo12Bit(value);
        // ROS_INFO_STREAM("Torque value: " << torque << " -> " << value
        //                 << " result: " << std::hex << std::uppercase
        //                 << static_cast<int>(result[0])
        //                 << static_cast<int>(result[1])
        //                 << static_cast<int>(result[2]));
        return result;
    }

    std::array<uint8_t, 16> MotorCommand::Combine4BitData(const double& angle, const double& speed, const double& kp, const double& kd, const double& torque) {
        std::array<uint8_t, 4> angleBits = AngleTransform(angle);
        std::array<uint8_t, 3> speedBits = SpeedTransform(speed);
        std::array<uint8_t, 3> kpBits = KpTransform(kp);
        std::array<uint8_t, 3> kdBits = KdTransform(kd);
        std::array<uint8_t, 3> torqueBits = TorqueTransform(torque);
        std::array<uint8_t, 16> result;
        auto iter = result.begin();
        std::copy(angleBits.begin(), angleBits.end(), result.begin());
        iter = iter + angleBits.size();
        std::copy(speedBits.begin(), speedBits.end(), iter);
        iter = iter + speedBits.size();
        std::copy(kpBits.begin(), kpBits.end(), iter);
        iter = iter + kpBits.size();
        std::copy(kdBits.begin(), kdBits.end(), iter);
        iter = iter + kdBits.size();
        std::copy(torqueBits.begin(), torqueBits.end(), iter);
        // std::stringstream ss;
        // ss << "Combined data: ";
        // for(auto res : result) {
        //     ss << std::hex << std::uppercase << static_cast<int>(res);
        // }
        // ROS_INFO_STREAM(ss.str());
        return result;
    }

    void MotorCommand::SendMotorStatus() {
        struct can_frame frame;
        int nBytes = read(socketID_, &frame, sizeof(struct can_frame));
        std::array<uint8_t, 16> nibbleCanData;
        std::array<uint8_t, 8> byteFrameArray;
        std::copy(std::begin(frame.data), std::end(frame.data), byteFrameArray.begin());
        nibbleCanData = BytesToNibbles(byteFrameArray);
    }

    std::array<uint8_t, 16> MotorCommand::BytesToNibbles(const std::array<uint8_t, 8>& dataset) {
        std::array<uint8_t, 16> result;
        for(size_t i = 0; i < dataset.size(); ++i) {
            uint8_t data = dataset.at(i);
            result.at(i * 2) = (data >> 4) & 0x0F;
            result.at(i * 2 + 1) = data & 0x0F;
        }
        std::stringstream ss;
        ss << "Bytes data: ";
        for(auto res : result) {
            ss << std::hex << std::uppercase << static_cast<int>(res);
        }
        ROS_INFO_STREAM(ss.str());
        return result;
    }
}