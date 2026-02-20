#include "FTServoInterface/STS_receive.h"

namespace air_grasp_chassis {

bool STSServoReceive::DefaultParse(const STSResponseFrame& responseFrame) {
    // Process the responseFrame as needed for Ping
    if (responseFrame.error != 0) {
        // ROS_WARN("FTServo Ping Error: %d", responseFrame.error);
        return false;
    }
    // ROS_INFO("FTServo Ping Successful for ID: %d", responseFrame.header.id);
    return true;
}

bool STSServoReceive::ReadPosition(const STSResponseFrame& responseFrame, std::vector<uint8_t>& rawPosition) {
    rawPosition.clear();
    if (responseFrame.error != 0) {
        // ROS_WARN("FTServo Read Position Error: %d", responseFrame.error);
        return false;
    }
    if (responseFrame.parameter.size() < 2) {
        // ROS_WARN("FTServo Read Position Response Too Short");
        return false;
    }
    // rawPosition.insert(rawPosition.end(), responseFrame.parameter.begin(), responseFrame.parameter.begin() + 2);
    rawPosition = responseFrame.parameter;
    return true;
}

bool STSServoReceive::ReadSpeed(const STSResponseFrame& responseFrame, std::vector<uint8_t>& rawSpeed) {
    rawSpeed.clear();
    if (responseFrame.error != 0) {
        // ROS_WARN("FTServo Read Speed Error: %d", responseFrame.error);
        return false;
    }
    if (responseFrame.parameter.size() < 2) {
        // ROS_WARN("FTServo Read Speed Response Too Short");
        return false;
    }
    // rawSpeed.insert(rawSpeed.end(), responseFrame.parameter.begin(), responseFrame.parameter.begin() + 2);
    rawSpeed = responseFrame.parameter;
    return true;
}


}
