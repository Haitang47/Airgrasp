#ifndef _STS_RECEIVE_H_
#define _STS_RECEIVE_H_

#include <ros/ros.h>

#include "FTServoInterface/STS_context.h"


namespace air_grasp_chassis {

class STSServoReceive {
public:
    STSServoReceive() = default;
    ~STSServoReceive() = default;

    bool DefaultParse(const STSResponseFrame& responseFrame);
    bool ReadPosition(const STSResponseFrame& responseFrame, std::vector<uint8_t>& rawPosition);
    bool ReadSpeed(const STSResponseFrame& responseFrame, std::vector<uint8_t>& rawSpeed);

};

}

#endif