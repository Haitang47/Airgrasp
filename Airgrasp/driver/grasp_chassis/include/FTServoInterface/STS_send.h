#ifndef _STS_SEND_H_
#define _STS_SEND_H_

#include "FTServoInterface/STS_context.h"

namespace air_grasp_chassis {

class STSServoSend {
public:
    STSServoSend() = default;
    ~STSServoSend() = default;

    STSRequestFrame Ping(uint8_t id);
    STSRequestFrame ReadPosition(uint8_t id);
    STSRequestFrame ReadSpeed(uint8_t id);
    STSRequestFrame WritePositionWithSpeed(uint8_t id, uint16_t position, uint16_t speed); // 适用于位置模式设定位置和速度
    STSRequestFrame CloseTorque(uint8_t id); // 关闭扭矩
    STSRequestFrame PositionCalibration(uint8_t id); // 位置校准
    STSRequestFrame SetPhase(uint8_t id, uint8_t phase); // 设置相位
    STSRequestFrame EPROMUnlock(uint8_t id, bool unlock);
    STSRequestFrame ChooseMode(uint8_t id, uint8_t mode);
    STSRequestFrame OpenLoopSpeed(uint8_t id, int16_t speed); // 适用于开环模式设定速度
    STSRequestFrame CloseLoopSpeed(uint8_t id, int16_t speed); // 适用于闭环模式设定速度

private:
    void SplitUint16ToUint8(uint16_t value, uint8_t& lowByte, uint8_t& highByte, bool isLittleEndian = true);


};



}



#endif