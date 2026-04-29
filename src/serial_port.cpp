#include "serial_port.hpp"
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <iostream>

SerialPort::SerialPort() : fd_(-1), baudrate_(115200), timeout_ms_(1000) {}

SerialPort::SerialPort(const std::string& device, int baudrate, int timeout_ms)
    : device_(device), baudrate_(baudrate), timeout_ms_(timeout_ms), fd_(-1) {
    open(device, baudrate, timeout_ms);
}

SerialPort::~SerialPort() {
    close();
}

bool SerialPort::open(const std::string& device, int baudrate, int timeout_ms) {
    if (fd_ != -1) close();
    device_ = device;
    baudrate_ = baudrate;
    timeout_ms_ = timeout_ms;

    fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ == -1) {
        std::cerr << "Failed to open device: " << device_ << std::endl;
        return false;
    }
    return configure();
}

bool SerialPort::configure() {
    struct termios tty;
    if (tcgetattr(fd_, &tty) != 0) {
        std::cerr << "tcgetattr failed" << std::endl;
        return false;
    }

    speed_t speed; //波特率数值
    switch (baudrate_) {
        case 9600:   speed = B9600; break;
        case 19200:  speed = B19200; break;
        case 38400:  speed = B38400; break;
        case 57600:  speed = B57600; break;
        case 115200: speed = B115200; break;
        default:     speed = B9600;
    }
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag |= CREAD | CLOCAL;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(INLCR | ICRNL | IGNCR);
    tty.c_oflag &= ~OPOST;

    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = timeout_ms_ / 100;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        std::cerr << "tcsetattr failed" << std::endl;
        return false;
    }
    return true;
}

bool SerialPort::write(const std::string& data, bool append_newline) {
    std::string out = data;
    if (append_newline) out += '\n';
    return write(out.c_str(), out.size());
}

bool SerialPort::write(const char* data, size_t len) {
    if (!isOpen()) return false;
    ssize_t written = ::write(fd_, data, len);
    if (written < 0 || static_cast<size_t>(written) != len) {
        std::cerr << "Write error: only " << written << " of " << len << " bytes written" << std::endl;
        return false;
    }
    return true;
}

bool SerialPort::write(const char* str) {
    return write(str, strlen(str));
}

void SerialPort::close() {
    if (fd_ != -1) {
        ::close(fd_);
        fd_ = -1;
    }
}