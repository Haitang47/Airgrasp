#include "FTServo/SCSerial.h"

namespace FTServo {

SCSerial::SCSerial()
{
	IOTimeOut = 100;
	fd = -1;
	txBufLen = 0;
}

SCSerial::SCSerial(u8 End):SCS(End)
{
	IOTimeOut = 100;
	fd = -1;
	txBufLen = 0;
}

SCSerial::SCSerial(u8 End, u8 Level):SCS(End, Level)
{
	IOTimeOut = 100;
	fd = -1;
	txBufLen = 0;
}

bool SCSerial::begin(int baudRate, const char* serialPort)
{
	if(fd != -1){
		close(fd);
		fd = -1;
	}
	// printf("servo port:%s\n", serialPort);
    if(serialPort == NULL)
		return false;
    fd = open(serialPort, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if(fd == -1){
		// perror("open:");
        return false;
	}
    fcntl(fd, F_SETFL, FNDELAY);
    tcgetattr(fd, &orgopt);
    tcgetattr(fd, &curopt);
    speed_t CR_BAUDRATE;
    CR_BAUDRATE = translateBaud(baudRate);
    cfsetispeed(&curopt, CR_BAUDRATE);
    cfsetospeed(&curopt, CR_BAUDRATE);

	// printf("serial speed %d\n", baudRate);
    //Mostly 8N1
    curopt.c_cflag &= ~PARENB;
    curopt.c_cflag &= ~CSTOPB;
    curopt.c_cflag &= ~CSIZE;
    curopt.c_cflag |= CS8;
    curopt.c_cflag |= CREAD;
    curopt.c_cflag |= CLOCAL;//disable modem statuc check
    cfmakeraw(&curopt);//make raw mode
    curopt.c_iflag &= ~(BRKINT | ICRNL | INPCK | ISTRIP | IXON);
    if(tcsetattr(fd, TCSANOW, &curopt) == 0){
        return true;
    }else{
		// perror("tcsetattr:");
		return false;
	}
}

speed_t SCSerial::translateBaud(int baudRate)
{
    speed_t CR_BAUDRATE;
    switch(baudRate){
    case 9600:
        CR_BAUDRATE = B9600;
        break;
    case 19200:
        CR_BAUDRATE = B19200;
        break;
    case 38400:
        CR_BAUDRATE = B38400;
        break;
    case 57600:
        CR_BAUDRATE = B57600;
        break;
    case 115200:
        CR_BAUDRATE = B115200;
        break;
    case 230400:
        CR_BAUDRATE = B230400;
        break;
    case 500000:
        CR_BAUDRATE = B500000;
        break;
    case 1000000:
        CR_BAUDRATE = B1000000;
        break;
    default:
        CR_BAUDRATE = B115200;
        break;
    }
    return CR_BAUDRATE;
}

bool SCSerial::isPortConnected(int baudRate, const char* serialPort)
{
    if(fd < 0) return false;
    if(serialPort && strlen(serialPort) > 0) {
        struct stat st;
        if(stat(serialPort, &st) != 0 || !S_ISCHR(st.st_mode)) return false;
    }
    struct termios t;
    if(tcgetattr(fd, &t) != 0) return false;
    int mstat = 0;
    if(ioctl(fd, TIOCMGET, &mstat) == -1) return false;
    
    return true;
}

int SCSerial::setBaudRate(int baudRate)
{ 
    if(fd==-1){
		return -1;
	}
    tcgetattr(fd, &orgopt);
    tcgetattr(fd, &curopt);
    speed_t CR_BAUDRATE;
    CR_BAUDRATE = translateBaud(baudRate);
    cfsetispeed(&curopt, CR_BAUDRATE);
    cfsetospeed(&curopt, CR_BAUDRATE);
    return 1;
}

int SCSerial::readSCS(unsigned char *nDat, int nLen)
{
    if (fd < 0 || !nDat || nLen <= 0) return -1;

    int rvLen = 0;

    while (true) {
        // 每一轮都要重置 fd_set 和 timeval
        fd_set fs_read;
        FD_ZERO(&fs_read);
        FD_SET(fd, &fs_read);

        struct timeval tv;
        tv.tv_sec  = 0;
        tv.tv_usec = IOTimeOut * 1000;  // 毫秒 -> 微秒

        int fs_sel = select(fd + 1, &fs_read, nullptr, nullptr, &tv);
        if (fs_sel > 0) {
            ssize_t got = ::read(fd, nDat + rvLen, nLen - rvLen);
            if (got > 0) {
                rvLen += static_cast<int>(got);
                if (rvLen < nLen) {
                    continue;          // 还没读满，下一轮继续
                } else {
                    return rvLen;      // 读满立即返回
                }
            } else if (got == 0) {
                // EOF：设备多半断开
                return rvLen;          // 或者 return -1; 看你的上层约定
            } else { // got < 0
                if (errno == EINTR)    // 被信号打断，重来
                    continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                    continue;          // 理论上不该发生（已就绪），容错继续
                return -1;             // EIO/ENODEV/EBADF 等：视为断开/错误
            }
        } else if (fs_sel == 0) {
            // 本轮超时，按你的原语义返回已读（可能为 0）
            return rvLen;
        } else { // fs_sel < 0
            if (errno == EINTR)        // 被信号打断，重来
                continue;
            return -1;                 // 其他错误：退出
        }
    }
}

int SCSerial::writeSCS(unsigned char *nDat, int nLen)
{
	while(nLen--){
		txBuf[txBufLen++] = *nDat++;
	}
	return txBufLen;
}

int SCSerial::writeSCS(unsigned char bDat)
{
	txBuf[txBufLen++] = bDat;
	return txBufLen;
}

void SCSerial::rFlushSCS()
{
	tcflush(fd, TCIFLUSH);
}

void SCSerial::wFlushSCS()
{
	if(txBufLen){
		txBufLen = write(fd, txBuf, txBufLen);
		txBufLen = 0;
	}
}

void SCSerial::end()
{
	fd = -1;
	close(fd);
}

}