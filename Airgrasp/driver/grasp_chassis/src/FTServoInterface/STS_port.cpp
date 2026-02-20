#include "FTServoInterface/STS_port.h"

namespace air_grasp_chassis {

speed_t STSPort::TranslateBaud(int baudRate) {
    speed_t crBaudrate;
    switch(baudRate){
    case 9600:
        crBaudrate = B9600;
        break;
    case 19200:
        crBaudrate = B19200;
        break;
    case 38400:
        crBaudrate = B38400;
        break;
    case 57600:
        crBaudrate = B57600;
        break;
    case 115200:
        crBaudrate = B115200;
        break;
    case 230400:
        crBaudrate = B230400;
        break;
    case 500000:
        crBaudrate = B500000;
        break;
    case 1000000:
        crBaudrate = B1000000;
        break;
    default:
        crBaudrate = B115200;
        break;
    }
    return crBaudrate;
}

bool STSPort::OpenPort(int baudRate, const char* serialPort) {
    if(port_ != -1) {
        close(port_);
        isPortValid_.store(false);
        port_ = -1;
    }
    if(serialPort && strlen(serialPort) > 0) {
        struct stat st;
        if(stat(serialPort, &st) != 0 || !S_ISCHR(st.st_mode)) {
            isPortValid_.store(false);
            return false;
        }
    }
    port_ = open(serialPort, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if(port_ == -1) {
        isPortValid_.store(false);
        return false;
    }
    fcntl(port_, F_SETFL, FNDELAY);
    tcgetattr(port_, &originalPortOpt_);
    currentPortOpt_ = originalPortOpt_;
    speed_t crBaudrate = TranslateBaud(baudRate);
    cfsetispeed(&currentPortOpt_, crBaudrate);
    cfsetospeed(&currentPortOpt_, crBaudrate);

    currentPortOpt_.c_cflag &= ~PARENB;
    currentPortOpt_.c_cflag &= ~CSTOPB;
    currentPortOpt_.c_cflag &= ~CSIZE;
    currentPortOpt_.c_cflag |= CS8;
    currentPortOpt_.c_cflag |= CREAD;
    currentPortOpt_.c_cflag |= CLOCAL;//disable modem statuc check
    cfmakeraw(&currentPortOpt_);//make raw mode
    currentPortOpt_.c_iflag &= ~(BRKINT | ICRNL | INPCK | ISTRIP | IXON);
    if(tcsetattr(port_, TCSANOW, &currentPortOpt_) != 0) {
        isPortValid_.store(false);
        return false;
    }
    isPortValid_.store(true);
    return true;
}

bool STSPort::IsPortConnected(int baudRate, const char* serialPort) {
    if(port_ < 0) {
        isPortValid_.store(false);
        return false;
    }
    if(serialPort && strlen(serialPort) > 0) {
        struct stat st;
        if(stat(serialPort, &st) != 0 || !S_ISCHR(st.st_mode)) {
            isPortValid_.store(false);
            return false;
        }
    }
    struct termios t;
    if(tcgetattr(port_, &t) != 0) {
        isPortValid_.store(false);
        return false;
    }
    int mstat = 0;
    if(ioctl(port_, TIOCMGET, &mstat) == -1) {
        isPortValid_.store(false);
        return false;
    }
    return true;
}

void STSPort::ClosePort() {
    if(port_ != -1) {
        tcsetattr(port_, TCSANOW, &originalPortOpt_);
        close(port_);
        isPortValid_.store(false);
        port_ = -1;
    }
}

void STSPort::DebugPrint(const std::vector<uint8_t>& data, const std::string& prefix) {
    std::string debugStr = prefix;
    for(const auto& byte : data) {
        char buf[4];
        snprintf(buf, sizeof(buf), "%02X ", byte);
        debugStr += buf;
    }
    ROS_INFO("%s", debugStr.c_str());
}

void STSPort::WriteData(const std::vector<uint8_t>& data) {
    if(port_ < 0 || !isPortValid_.load()) {
        ROS_ERROR("Port is not valid, cannot write data.");
        return;
    }
    ssize_t totalWitten = 0;
    const uint8_t* buffer = data.data();
    size_t dataSize = data.size();
    // write
    while(totalWitten < static_cast<ssize_t>(dataSize)) {
        ssize_t written = ::write(port_, buffer + totalWitten, dataSize - totalWitten);
        if (written < 0) {
            if (errno == EINTR) {
                ROS_WARN("[STSPort] write interrupted by signal, retrying.");
                continue;             // 被中断则重试
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                usleep(1000);                         // 短暂等待再重试（非阻塞模式） 1ms
                ROS_WARN("[STSPort] write would block, retrying.");
                continue;
            }
            ROS_ERROR("[STSPort] write error: %s", strerror(errno));
            break;
        }
        totalWitten += written;
    }
    tcdrain(port_);
    // DebugPrint(data, "[STSPort] Written Data: ");
}

ssize_t STSPort::ReadRawData(uint8_t* outBuffer, size_t expectedSize, int timeout) {
    size_t totalRead = 0;
    int remainingTime = timeout;
    const int sliceTime = 10; // 每次poll分片等待
    while (totalRead < expectedSize) {
        // 等待可读事件
        struct pollfd pfd { port_, POLLIN, 0 };
        int pr = poll(&pfd, 1, remainingTime > 0 ? std::min(sliceTime, remainingTime) : -1);
        // 此时无数据可读
        if (pr == 0) {
            if (timeout >= 0) {
                remainingTime -= sliceTime;
                if (remainingTime <= 0) {
                    errno = EAGAIN;
                    break; // 超时
                }
            }
            continue; // 继续等待
        }
        if (pr < 0) {
            if (errno == EINTR) continue;
            ROS_ERROR("[STSPort] poll error: %s", strerror(errno));
            return -1;
        }
        // 实际读取
        ssize_t r = ::read(port_, outBuffer + totalRead, expectedSize - totalRead);
        if (r < 0) {
            if (errno == EINTR) continue; // 被信号打断，重试
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                usleep(1000);
                continue; // 非阻塞下暂时没数据，继续轮询
            }
            ROS_ERROR("[STSPort] read, error: %s", strerror(errno));
            return -1; // 真错误
        }
        if (r == 0) break; // 串口关闭或无数据
        totalRead += r;
    }
    return (ssize_t)totalRead;
}

bool STSPort::ReadData(const STSFrameHeader& header, size_t expectLength, std::vector<uint8_t>& outData) {
    outData.clear();
    if(ROS_UNLIKELY(expectLength <= 2)) {
        ROS_ERROR("expectLength must be > 2");
        return false;
    }
    if(port_ < 0 || !isPortValid_.load()) {
        ROS_ERROR("Port is not valid, cannot read data.");
        return false;
    }
    std::vector<uint8_t> buffer(expectLength);
    ssize_t byteReadFinal = 0;
    ssize_t bytesReadTmp = ReadRawData(buffer.data(), 2, READ_TIMEOUT);
    if(bytesReadTmp < 2) {
        // ROS_ERROR("Failed to read header from port.");
        return false;
    }
    byteReadFinal += bytesReadTmp;
    if(buffer.at(0) != header.PRE1 || buffer.at(1) != header.PRE2) {
        ROS_ERROR("Invalid header received.");
        return false;
    }
    bytesReadTmp = ReadRawData(buffer.data() + 2, expectLength - 2, 0);
    if(bytesReadTmp < 0) {
        ROS_ERROR("Failed to read remaining data from port.");
        return false;
    }
    byteReadFinal += bytesReadTmp;
    buffer.resize(byteReadFinal);
    outData.swap(buffer);
    // DebugPrint(outData, "[STSPort] Read Data: ");
    return true;    
}

}