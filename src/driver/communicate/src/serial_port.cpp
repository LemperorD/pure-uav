#include "serial_port.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace pure_uav {

SerialPort::~SerialPort() {
    close();
}

bool SerialPort::open(const std::string& device, int baud) { //打开串口
    std::lock_guard<std::mutex> lk(fd_mutex_);
    closeUnlocked();
    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);  //可读可写，非阻塞
    if (fd_ < 0) {
        std::cout << "open failed: "
              << std::strerror(errno)
              << ", errno = " << errno
              << std::endl;
        return false;
    }

    termios tty{};  //保存串口参数的结构体
    if (tcgetattr(fd_, &tty) != 0) {   //将fd_对应的串口的参数拷贝进tty
        closeUnlocked();
        return false;
    }

    // 波特率映射
    speed_t speed;
    switch (baud) {
        case 57600:
            speed = B57600;
            break;
        case 115200:
            speed = B115200;
            break;
        case 230400:
            speed = B230400;
            break;
        case 460800:
            speed = B460800;
            break;
        case 921600:
            speed = B921600;
            break;
        case 1500000:  // 24MHz/16 = 1.5Mbps、分频 N=1、误差 0
            speed = B1500000;
            break;
        default:
            closeUnlocked();  // 不支持的波特率，明确失败而非静默映射
            return false;
    }
    cfsetispeed(&tty, speed); //发送波特率
    cfsetospeed(&tty, speed);  //接收波特率

    // 8N1，无流控
    tty.c_cflag &= ~PARENB;  // 无校验位
    tty.c_cflag &= ~CSTOPB;  // 1 停止位
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;      // 8 数据位
    tty.c_cflag &= ~CRTSCTS; // 关硬件流控
    tty.c_cflag |= CREAD | CLOCAL;

    // raw mode
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ECHONL | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);  // 关软件流控
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~OPOST;

    // 非阻塞：VMIN=0, VTIME=0
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        closeUnlocked();
        return false;
    }

    return true;
}

bool SerialPort::isOpen() const {
    std::lock_guard<std::mutex> lk(fd_mutex_);
    return fd_ >= 0;
}

void SerialPort::close() {
    std::lock_guard<std::mutex> lk(fd_mutex_);
    closeUnlocked();
}

void SerialPort::closeUnlocked() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

ssize_t SerialPort::read(uint8_t* buf, size_t len) {    //读取返回读取字节数
    std::lock_guard<std::mutex> lk(fd_mutex_);
    return ::read(fd_, buf, len);
}

int SerialPort::pollIn(int timeout_ms, short* revents) {
    std::lock_guard<std::mutex> lk(fd_mutex_);
    if (revents) *revents = 0;
    if (fd_ < 0) return -1;
    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int r = ::poll(&pfd, 1, timeout_ms);
    if (revents) *revents = pfd.revents;
    return r;
}

ssize_t SerialPort::write(const uint8_t* buf, size_t len) {  //发送返回发送字节数
    std::lock_guard<std::mutex> lk(fd_mutex_);
    return ::write(fd_, buf, len);
}

void SerialPort::flush() {
    std::lock_guard<std::mutex> lk(fd_mutex_);
    if (fd_ >= 0) {
        tcflush(fd_, TCIFLUSH);
    }
}

}  // namespace pure_uav
