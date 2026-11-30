#pragma once
#include <atomic>
#include <chrono>
#include <thread>
#include <rclcpp/rclcpp.hpp>

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>

namespace serial
{
    class IOException : public std::runtime_error
    {
    public:
        explicit IOException(const std::string& what) : std::runtime_error(what) {}
    };

    class Timeout
    {
    public:
        static Timeout simpleTimeout(int milliseconds)
        {
            Timeout t;
            t.read_total_time_first = milliseconds;
            t.read_char_time = milliseconds;
            t.write_total_time_first = milliseconds;
            return t;
        }
        int read_total_time_first = 0;
        int read_total_time_intermediate = 0;
        int read_char_time = 0;
        int write_total_time_first = 0;
        int write_total_time_intermediate = 0;
    };

    class Serial
    {
    public:
        Serial() = default;
        ~Serial()
        {
            if (isOpen())
            {
                close();
            }
        }
        Serial(const Serial&) = delete;
        Serial& operator=(const Serial&) = delete;

        void setPort(const std::string& port) { port_ = port; }
        void setBaudrate(unsigned long baudrate) { baudrate_ = baudrate; }
        void setTimeout(const Timeout&) {}   // 只发不收, 占位

        bool open()
        {
            if (isOpen())
            {
                return true;
            }
            fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
            if (fd_ < 0)
            {
                throw IOException("open " + port_ + " failed: " + std::strerror(errno));
            }
            struct termios tio;
            if (tcgetattr(fd_, &tio) != 0)
            {
                ::close(fd_);
                fd_ = -1;
                throw IOException("tcgetattr " + port_ + " failed: " + std::strerror(errno));
            }
            cfmakeraw(&tio);
            const speed_t speed = baud_to_speed_(baudrate_);
            if (speed == B0)
            {
                ::close(fd_);
                fd_ = -1;
                throw IOException("unsupported baudrate: " + std::to_string(baudrate_));
            }
            cfsetispeed(&tio, speed);
            cfsetospeed(&tio, speed);
            tio.c_cflag |= (CLOCAL | CREAD);
            tio.c_cflag &= ~CSTOPB;   // 1 stop bit
            tio.c_cflag &= ~PARENB;   // no parity
            tio.c_cflag &= ~CSIZE;
            tio.c_cflag |= CS8;
            tio.c_cc[VMIN]  = 0;
            tio.c_cc[VTIME] = 0;
            if (tcsetattr(fd_, TCSANOW, &tio) != 0)
            {
                ::close(fd_);
                fd_ = -1;
                throw IOException("tcsetattr " + port_ + " failed: " + std::strerror(errno));
            }
            return true;
        }

        bool isOpen() const { return fd_ >= 0; }

        void close()
        {
            if (fd_ >= 0)
            {
                ::close(fd_);
                fd_ = -1;
            }
        }

        size_t write(const std::string& data)
        {
            if (fd_ < 0)
            {
                throw IOException("port not open: " + port_);
            }
            size_t total = 0;
            while (total < data.size())
            {
                const ssize_t n = ::write(fd_, data.data() + total, data.size() - total);
                if (n < 0)
                {
                    if (errno == EINTR || errno == EAGAIN)
                    {
                        std::this_thread::sleep_for(std::chrono::microseconds(100));
                        continue;
                    }
                    throw IOException("write " + port_ + " failed: " + std::strerror(errno));
                }
                total += static_cast<size_t>(n);
            }
            return total;
        }

    private:
        static speed_t baud_to_speed_(unsigned long baudrate)
        {
            switch (baudrate)
            {
            case 9600:   return B9600;
            case 19200:  return B19200;
            case 38400:  return B38400;
            case 57600:  return B57600;
            case 115200: return B115200;
            case 230400: return B230400;
            case 460800: return B460800;
            case 921600: return B921600;
            default:     return B0;
            }
        }

        std::string port_;
        unsigned long baudrate_ = 115200;
        int fd_ = -1;
    };
}

class SerialSenderNode : public rclcpp::Node
{
public:
    SerialSenderNode() : Node("serialsender_node")
    {
        serial_port_.setPort("/dev/ttyUSB0");
        serial_port_.setBaudrate(115200);
        serial::Timeout to = serial::Timeout::simpleTimeout(100);
        serial_port_.setTimeout(to);
        
        try
        {
            serial_port_.open();
            RCLCPP_INFO(this->get_logger(), "Serial port opened");
        }
        catch (serial::IOException& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Unable to open serial port: %s", e.what());
        }

        is_running_ = true;
        send_thread_ = std::thread(&SerialSenderNode::sendLoop, this);
    }

    ~SerialSenderNode()
    {
        is_running_ = false;
        if(send_thread_.joinable())
        {
            send_thread_.join();
        }
        if (serial_port_.isOpen())
        {
            serial_port_.close();
            RCLCPP_INFO(this->get_logger(), "Serial port closed");
        }
    }

    void setBrightness(bool is_bright)
    {
        is_bright_ = is_bright;
    }

    // 预约点灯: 系统时钟(Unix us, 与 tti.t_plate_us() 同域)到点时把 is_bright 置 1
    // 一次性触发, 到点后自动解除; 重复调用会重新预约(覆盖旧目标)
    void scheduleLight(uint64_t target_unix_us)
    {
        light_target_us_ = target_unix_us;
    }

private:
    static uint64_t now_us()
    {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::system_clock::now().time_since_epoch()).count();
    }
    void sendLoop()
    {
        while (is_running_ && rclcpp::ok())
        {
            const uint64_t target = light_target_us_.load();
            if (target != 0 && now_us() >= target)
            {
                is_bright_ = true;
                light_target_us_.store(0);   // 一次性, 防重复触发
            }
            if (serial_port_.isOpen())
            {
                std::string cmd = is_bright_.load() ? "1" : "0";
                try
                {
                    serial_port_.write(cmd);
                    std::this_thread::sleep_for(std::chrono::microseconds(500)); 
                }
                catch(const std::exception& e)
                {
                    RCLCPP_ERROR(this->get_logger(), "Write error: %s", e.what());
                }
            }
            else
            {
                // 端口未打开(板子未插/打开失败): 降频轮询, 避免空转
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
    }

    serial::Serial serial_port_;
    std::atomic<bool> is_bright_{false};
    std::atomic<bool> is_running_{false};
    std::atomic<uint64_t> light_target_us_{0};   // 0 = 无预约
    std::thread send_thread_;
};