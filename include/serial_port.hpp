#ifndef SERIAL_PORT_HPP
#define SERIAL_PORT_HPP

#include <string>
#include <cstdint>

class SerialPort {
public:
    // 无参构造，需要之后调用 open()
    SerialPort();
    // 带参构造，自动打开串口
    SerialPort(const std::string& device, int baudrate, int timeout_ms = 1000);
    ~SerialPort();

    // 打开串口
    bool open(const std::string& device, int baudrate, int timeout_ms = 1000);
    // 关闭串口
    void close();

    // 发送字符串
    bool write(const std::string& data, bool append_newline = false);
    // 发送原始字节流
    bool write(const char* data, size_t len);
    // 发送 C 字符串
    bool write(const char* str);

    // 检查是否已打开
    bool isOpen() const { return fd_ != -1; }

private:
    std::string device_;
    int baudrate_;
    int timeout_ms_;
    int fd_;   // 文件描述符

    bool configure();
};

#endif // SERIAL_PORT_HPP