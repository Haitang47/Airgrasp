#ifndef _STS_PORT_H_
#define _STS_PORT_H_

#include <termios.h>
#include <fcntl.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <atomic>
#include <vector>
#include <poll.h>
#include <ros/ros.h>
#include <ros/macros.h> 
#include "FTServoInterface/STS_context.h"

namespace air_grasp_chassis {

class STSPort {
public:
    static const int READ_TIMEOUT = 1.0; // ms
    STSPort() = default;
    ~STSPort() = default;

    bool OpenPort(int baudRate, const char* serialPort);
    bool IsPortConnected(int baudRate, const char* serialPort);
    void ClosePort();
    bool IsPortValid() const { return isPortValid_.load(); }
    void WriteData(const std::vector<uint8_t>& data);
    // timeout ms
    bool ReadData(const STSFrameHeader& header, size_t expectLength, std::vector<uint8_t>& outData);

private:
    speed_t TranslateBaud(int baudRate);
    void DebugPrint(const std::vector<uint8_t>& data, const std::string& prefix);
    ssize_t ReadRawData(uint8_t* outBuffer, size_t expectedSize, int timeout = READ_TIMEOUT);

private:
    int port_ = -1;
    struct termios originalPortOpt_;
    struct termios currentPortOpt_;
    std::atomic<bool> isPortValid_{false};
};

}


#endif