#include "FTServoInterface/STS_send.h"

namespace air_grasp_chassis {

void STSServoSend::SplitUint16ToUint8(uint16_t value, uint8_t& lowByte, uint8_t& highByte, bool isLittleEndian) {
    if (isLittleEndian) {
        lowByte  = static_cast<uint8_t>(value & 0xFF);
        highByte = static_cast<uint8_t>((value >> 8) & 0xFF);
    } else {
        highByte = static_cast<uint8_t>(value & 0xFF);
        lowByte  = static_cast<uint8_t>((value >> 8) & 0xFF);
    }
}

STSRequestFrame STSServoSend::Ping(uint8_t id) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::PING;
    requestFrame.header.length = 2; // instruction + checksum
    requestFrame.operation = OperationType::PING;
    return requestFrame;
}

STSRequestFrame STSServoSend::ReadPosition(uint8_t id) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::READ;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::CURRENT_POSITION)); // Position address low byte
    requestFrame.parameter.push_back(0x02); // Length to read (2 bytes for position)
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::READ_POSITION;
    return requestFrame;
}

STSRequestFrame STSServoSend::ReadSpeed(uint8_t id) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::READ;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::CURRENT_SPEED)); // Speed address low byte
    requestFrame.parameter.push_back(0x02); // Length to read (2 bytes for speed)
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::READ_SPEED;
    return requestFrame;
}

STSRequestFrame STSServoSend::WritePositionWithSpeed(uint8_t id, uint16_t position, uint16_t speed) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::WRITE;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::TARGET_POSITION)); // Target Position address low byte
    uint8_t low, high;
    SplitUint16ToUint8(position, low, high);
    requestFrame.parameter.push_back(low);  // Target Position low byte
    requestFrame.parameter.push_back(high); // Target Position high byte
    requestFrame.parameter.push_back(0x00); // Open Loop Speed low byte (0 for position mode)
    requestFrame.parameter.push_back(0x00); // Open Loop Speed high byte (0 for position mode)
    SplitUint16ToUint8(speed, low, high);
    requestFrame.parameter.push_back(low);  // Moving Speed low byte
    requestFrame.parameter.push_back(high); // Moving Speed high byte
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::WRITE_POSITION_WITH_SPEED;
    return requestFrame;
}

STSRequestFrame STSServoSend::CloseTorque(uint8_t id) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::WRITE;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::TORQUE_SWITCH)); // Torque Switch address
    requestFrame.parameter.push_back(0x00); // Disable torque
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::CLOSE_TORQUE; // No specific operation type defined for CloseTorque
    return requestFrame;
}

STSRequestFrame STSServoSend::PositionCalibration(uint8_t id) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::WRITE;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::TORQUE_SWITCH)); // Torque Switch address
    requestFrame.parameter.push_back(0x80); // 128 for position calibration
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::POSITION_CALIBRATION;
    return requestFrame;
}

STSRequestFrame STSServoSend::SetPhase(uint8_t id, uint8_t phase) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::WRITE;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::SET_PHASE)); // Set Phase address
    requestFrame.parameter.push_back(phase); // Phase value
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::SET_PHASE;
    return requestFrame;
}

STSRequestFrame STSServoSend::EPROMUnlock(uint8_t id, bool unlock) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::WRITE;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::EPROM_LOCK)); // Lock EPROM address
    requestFrame.parameter.push_back(unlock ? 0x00 : 0x01); // 0x00 to unlock, 0x01 to lock
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::EPROM_UNLOCK; // No specific operation type defined for EPROMLock
    return requestFrame;
}

STSRequestFrame STSServoSend::ChooseMode(uint8_t id, uint8_t mode) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::WRITE;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::MODE_SELECT)); // Mode Select address
    requestFrame.parameter.push_back(mode); // Mode value
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::MODE_SELECT;
    return requestFrame;
}

STSRequestFrame STSServoSend::OpenLoopSpeed(uint8_t id, int16_t speed) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::WRITE;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::OPEN_LOOP_SPEED)); // Open Loop Speed address
    uint8_t low, high;
    SplitUint16ToUint8(static_cast<uint16_t>(speed), low, high);
    requestFrame.parameter.push_back(low);  // Open Loop Speed low byte
    requestFrame.parameter.push_back(high); // Open Loop Speed high byte
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::OPEN_LOOP_SPEED;
    return requestFrame;
}

STSRequestFrame STSServoSend::CloseLoopSpeed(uint8_t id, int16_t speed) {
    STSRequestFrame requestFrame;
    requestFrame.header.id = id;
    requestFrame.instruction = STSInstruction::WRITE;
    requestFrame.parameter.push_back(static_cast<uint8_t>(CommandMemory::CLOSE_LOOP_SPEED)); // Close Loop Speed address
    uint8_t low, high;
    SplitUint16ToUint8(static_cast<uint16_t>(speed), low, high);
    requestFrame.parameter.push_back(low);  // Close Loop Speed low byte
    requestFrame.parameter.push_back(high); // Close Loop Speed high byte
    requestFrame.header.length = 2 + requestFrame.parameter.size(); // instruction + parameters + checksum
    requestFrame.operation = OperationType::CLOSE_LOOP_SPEED;
    return requestFrame;
}

}