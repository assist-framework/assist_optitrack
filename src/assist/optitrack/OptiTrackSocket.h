#pragma once

#ifdef _WIN32
#  include <winsock2.h>
#  include <ws2tcpip.h>
#else
#  include <arpa/inet.h>
#  include <cerrno>
#  include <fcntl.h>
#  include <poll.h>
#  include <sys/socket.h>
#  include <unistd.h>
#endif

#include <cstddef>

namespace assist::optitrack::socket_detail {

#ifdef _WIN32
using Socket = SOCKET;
using SocketLength = int;
constexpr Socket invalid = INVALID_SOCKET;
constexpr int interrupted = WSAEINTR;
constexpr int wouldBlock = WSAEWOULDBLOCK;
constexpr int inProgress = WSAEWOULDBLOCK;
constexpr int readFlags = 0;
constexpr int writeFlags = 0;

inline bool initialize() {
    struct Winsock {
        WSADATA data{};
        const int result = WSAStartup(MAKEWORD(2, 2), &data);
        ~Winsock() { if (result == 0) WSACleanup(); }
    };
    static const Winsock winsock;
    return winsock.result == 0;
}

inline int lastError() { return WSAGetLastError(); }
inline bool retryLater(int error) { return error == wouldBlock; }
inline void closeSocket(Socket fd) { ::closesocket(fd); }
inline bool nonblocking(Socket fd) {
    u_long enabled = 1;
    return ::ioctlsocket(fd, FIONBIO, &enabled) == 0;
}

inline bool connectReady(Socket fd) {
    fd_set writable;
    fd_set failed;
    FD_ZERO(&writable);
    FD_ZERO(&failed);
    FD_SET(fd, &writable);
    FD_SET(fd, &failed);
    timeval timeout{};
    return ::select(0, nullptr, &writable, &failed, &timeout) > 0;
}
#else
using Socket = int;
using SocketLength = socklen_t;
constexpr Socket invalid = -1;
constexpr int interrupted = EINTR;
constexpr int inProgress = EINPROGRESS;
constexpr int readFlags = MSG_DONTWAIT;
constexpr int writeFlags = MSG_DONTWAIT | MSG_NOSIGNAL;

inline bool initialize() { return true; }
inline int lastError() { return errno; }
inline bool retryLater(int error) { return error == EAGAIN || error == EWOULDBLOCK; }
inline void closeSocket(Socket fd) { ::close(fd); }
inline bool nonblocking(Socket fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

inline bool connectReady(Socket fd) {
    pollfd descriptor{};
    descriptor.fd = fd;
    descriptor.events = POLLOUT;
    return ::poll(&descriptor, 1, 0) > 0;
}
#endif

inline auto receive(Socket fd, char* data, std::size_t length) {
    return ::recv(fd, data, static_cast<int>(length), readFlags);
}

inline auto send(Socket fd, const char* data, std::size_t length) {
    return ::send(fd, data, static_cast<int>(length), writeFlags);
}

} // namespace assist::optitrack::socket_detail
