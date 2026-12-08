#include "mcu/tcp_client.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <climits>
#include <stdexcept>
#include <system_error>

namespace
{
void socket_error(const char * operation)
{
    throw std::system_error(errno, std::generic_category(), operation);
}
}

TcpClient::TcpClient(const std::string & ip, uint16_t port)
: ip_(ip), port_(port)
{
    in_addr address{};
    if (inet_pton(AF_INET, ip_.c_str(), &address) != 1 || port_ == 0) {
        throw std::invalid_argument("MCU address must be an IPv4 literal with a nonzero port");
    }
}

TcpClient::~TcpClient()
{
    close();
}

void TcpClient::close() noexcept
{
    if (socket_ >= 0) {
        ::close(socket_);
        socket_ = -1;
    }
}

bool TcpClient::wait(short events, std::chrono::steady_clock::time_point deadline)
{
    if (socket_ < 0) {
        throw std::logic_error("TCP socket is not connected");
    }
    while (true) {
        const auto remaining = deadline - std::chrono::steady_clock::now();
        if (remaining <= std::chrono::steady_clock::duration::zero()) {
            return false;
        }
        const auto milliseconds = std::chrono::ceil<std::chrono::milliseconds>(remaining).count();
        pollfd descriptor{socket_, events, 0};
        const int result = ::poll(&descriptor, 1, static_cast<int>(
                std::min<decltype(milliseconds)>(milliseconds, INT_MAX)));
        if (result > 0) {
            if ((descriptor.revents & POLLNVAL) != 0) {
                throw std::runtime_error("TCP poll: invalid socket");
            }
            return true;
        }
        if (result == 0) {
            return false;
        }
        if (errno != EINTR) {
            socket_error("TCP poll");
        }
    }
}

void TcpClient::connect(std::chrono::milliseconds timeout)
{
    close();
    if (timeout.count() <= 0) {
        throw std::invalid_argument("TCP connect timeout must be positive");
    }
    socket_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (socket_ < 0) {
        socket_error("TCP socket");
    }
    try {
        const int no_delay = 1;
        if (::setsockopt(socket_, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay)) < 0) {
            socket_error("TCP setsockopt TCP_NODELAY");
        }
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(port_);
        inet_pton(AF_INET, ip_.c_str(), &address.sin_addr);
        if (::connect(socket_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
            if (errno != EINPROGRESS) {
                socket_error("TCP connect");
            }
            if (!wait(POLLOUT, std::chrono::steady_clock::now() + timeout)) {
                throw std::runtime_error("TCP connect timed out");
            }
            int error = 0;
            socklen_t length = sizeof(error);
            if (::getsockopt(socket_, SOL_SOCKET, SO_ERROR, &error, &length) < 0) {
                socket_error("TCP getsockopt");
            }
            if (error != 0) {
                throw std::system_error(error, std::generic_category(), "TCP connect");
            }
        }
    } catch (...) {
        close();
        throw;
    }
}

void TcpClient::send_all(
    const uint8_t * data, std::size_t size, std::chrono::milliseconds timeout)
{
    if (timeout.count() <= 0 || (size > 0 && data == nullptr)) {
        throw std::invalid_argument("TCP send requires valid data and a positive timeout");
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::size_t sent = 0;
    while (sent < size) {
        if (!wait(POLLOUT, deadline)) {
            throw std::runtime_error("TCP send timed out");
        }
        const auto count = ::send(socket_, data + sent, size - sent, MSG_NOSIGNAL);
        if (count > 0) {
            sent += static_cast<std::size_t>(count);
        } else if (count == 0) {
            throw std::runtime_error("TCP send: peer disconnected");
        } else if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            socket_error("TCP send");
        }
    }
}

std::vector<uint8_t> TcpClient::receive(std::chrono::milliseconds timeout)
{
    if (timeout.count() <= 0) {
        throw std::invalid_argument("TCP receive timeout must be positive");
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (wait(POLLIN, deadline)) {
        std::array<uint8_t, 4096> buffer{};
        const auto count = ::recv(socket_, buffer.data(), buffer.size(), 0);
        if (count > 0) {
            return {buffer.begin(), buffer.begin() + count};
        }
        if (count == 0) {
            throw std::runtime_error("TCP receive: peer disconnected");
        }
        if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            socket_error("TCP receive");
        }
    }
    return {};
}
