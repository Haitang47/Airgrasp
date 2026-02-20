#ifndef _STS_CONTEXT_H_
#define _STS_CONTEXT_H_

#include <cstdint>
#include <vector>

namespace air_grasp_chassis {

enum class STSInstruction : uint8_t {
    PING = 0x01,
    READ = 0x02,
    WRITE = 0x03,
    REG_WRITE = 0x04,
    ACTION = 0x05,
    PARAMETER_RECOVERY = 0x06,
    REBOOT = 0x08,
    PARAMETER_BACKUP = 0x09,
    SYCNREAD = 0x82,
    SYNCWRITE = 0x83,
    RESET = 0x0A,
    POSITION_RESET = 0x0B
};

enum class OperationType : uint8_t {
    IDLE = 0,
    PING,
    READ_POSITION,
    READ_SPEED,
    WRITE_POSITION_WITH_SPEED,  // 位置模式下写入位置和速度
    CLOSE_TORQUE,
    SET_PHASE,
    EPROM_UNLOCK,
    POSITION_CALIBRATION,
    MODE_SELECT,
    OPEN_LOOP_SPEED,
    CLOSE_LOOP_SPEED
};

enum class CommandMemory : uint8_t {
    CURRENT_POSITION = 0x38,
    CURRENT_SPEED = 0x3A,
    TORQUE_SWITCH = 0x28,
    TARGET_POSITION = 0x2A,
    OPEN_LOOP_SPEED = 0x2C,
    MOVING_SPEED = 0x2E,
    EPROM_LOCK = 0x37,
    SET_PHASE = 0x12,
    MODE_SELECT = 0x21,
    CLOSE_LOOP_SPEED = 0x2E
};

enum class WorkMode : uint8_t {
    POSITION_MODE = 0,
    SPEED_MODE = 1,
    OPEN_PWM_MODE = 2,
    IDLE_MODE = 3
};

struct STSFrameHeader {
    uint8_t PRE1 = 0xFF;
    uint8_t PRE2 = 0xFF;
    uint8_t id = 0;
    uint8_t length = 0;
};

struct STSRequestFrame {
    STSFrameHeader header;
    STSInstruction instruction;
    std::vector<uint8_t> parameter;
    uint8_t checksum;
    OperationType operation = OperationType::IDLE;
};

struct STSResponseFrame {
    STSFrameHeader header;
    uint8_t error;
    std::vector<uint8_t> parameter;
    uint8_t checksum;
};

struct STSVarifiedFrame {
    STSRequestFrame request;
    STSResponseFrame response;
};

}

#endif