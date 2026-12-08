#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

class TcpClient
{
public:
    TcpClient(const std::string & ip, uint16_t port);
    ~TcpClient();
    TcpClient(const TcpClient &) = delete;
    TcpClient & operator=(const TcpClient &) = delete;

    void connect(std::chrono::milliseconds timeout);
    void close() noexcept;
    void send_all(const uint8_t * data, std::size_t size,
        std::chrono::milliseconds timeout);
    std::vector<uint8_t> receive(std::chrono::milliseconds timeout);

private:
    bool wait(short events, std::chrono::steady_clock::time_point deadline);
    std::string ip_;
    uint16_t port_;
    int socket_{-1};
};
