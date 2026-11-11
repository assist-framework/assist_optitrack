#pragma once

#include <assist/optitrack/ConnectToOptiTrack.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/Base.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <arpa/inet.h>
#include <poll.h>
#include <string>
#include <utility>
#include <vector>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace assist::optitrack {

// Native implementation of SOFA NetworkPlugin's TCPserver/SceneStreamer for
// the two OptiTrack objects. The legacy protocol uses native-endian int32
// length-prefixed TCP frames, zero-terminated strings and raw double arrays.
// Requests: "info" or "update" followed by name, type and template strings.
// Responses: 'i' followed by the object catalogue, or 'u' and object data.
class OptiTrackSceneStreamer : public core::SimpleTaskNode,
                               public core::TaskInput_OnAnySignal {
public:
    using Rigid = core::Rigid<3, double>::Coord;
    core::Params<int> d_port;
    core::DataLinkIn<std::vector<Vec3d>> d_trackedMarkers;
    core::DataLinkIn<std::vector<Rigid>> d_trackedRigidMarkers;

    OptiTrackSceneStreamer()
        : core::TaskInput_OnAnySignal("signal", "Service scene-streaming requests")
        , d_port(_init(1234, "port", "Legacy TCP scene-streaming port"))
        , d_trackedMarkers(_init("trackedMarkers", "Tracked marker positions"))
        , d_trackedRigidMarkers(_init("trackedRigidMarkers", "Tracked rigid poses")) {}

    ~OptiTrackSceneStreamer() override {
        for (const Client& client : m_clients) ::close(client.fd);
        if (m_listener >= 0) ::close(m_listener);
    }

    void on_any_signal() override {
        if (!ensureListening()) return;
        acceptClients();
        ++m_revision;
        for (auto it = m_clients.begin(); it != m_clients.end();) {
            if (readRequests(*it) && flushReplies(*it)) {
                ++it;
            } else {
                ::close(it->fd);
                it = m_clients.erase(it);
            }
        }
    }

private:
    struct Client {
        int fd;
        std::string incoming;
        std::string outgoing;
        explicit Client(int socket) : fd(socket) {}
    };
    static constexpr std::size_t kMaxFrame = 4 * 1024 * 1024;
    static constexpr std::size_t kMaxBuffered = 8 * 1024 * 1024;
    static constexpr const char* kPositionName = "optitrack";
    static constexpr const char* kRigidName = "rigid";
    static constexpr const char* kPositionType = "NetworkPosition";
    static constexpr const char* kRigidType = "NetworkRigid";

    static void appendInt(std::string& dst, std::int32_t value) {
        dst.append(reinterpret_cast<const char*>(&value), sizeof(value));
    }
    static void appendDouble(std::string& dst, double value) {
        dst.append(reinterpret_cast<const char*>(&value), sizeof(value));
    }
    // The old WriteAccessor::write(std::string) sends bytes and a trailing NUL.
    static void appendString(std::string& dst, const std::string& value) {
        dst.append(value);
        dst.push_back('\0');
    }
    static bool readString(const std::string& src, std::size_t& pos, std::string& value) {
        const auto end = src.find('\0', pos);
        if (end == std::string::npos) return false;
        value.assign(src, pos, end - pos);
        pos = end + 1;
        return true;
    }
    static void appendObjectId(std::string& response, const char* name,
                               const char* type, std::int32_t revision) {
        appendString(response, name);
        appendString(response, type);
        appendString(response, ""); // Non-templated legacy SOFA component.
        appendInt(response, revision);
    }
    // DataSocket::flush() sends an int32 payload size then the bytes.
    static bool queueFrame(Client& client, const std::string& response) {
        if (response.size() > kMaxFrame || client.outgoing.size() + response.size() + 4 > kMaxBuffered)
            return false;
        appendInt(client.outgoing, static_cast<std::int32_t>(response.size()));
        client.outgoing += response;
        return true;
    }
    bool serviceRequest(Client& client, const std::string& request) {
        std::size_t pos = 0;
        std::string command;
        if (!readString(request, pos, command)) return false;
        std::string response;
        if (command == "info" && pos == request.size()) {
            response.push_back('i');
            appendInt(response, 2);
            appendObjectId(response, kPositionName, kPositionType, m_revision);
            appendObjectId(response, kRigidName, kRigidType, m_revision);
            return queueFrame(client, response);
        }
        if (command != "update") return false;
        std::string name, type, templ;
        if (!readString(request, pos, name) || !readString(request, pos, type) ||
            !readString(request, pos, templ) || pos != request.size()) return false;
        if (!templ.empty()) return true;
        const bool isPosition = name == kPositionName && type == kPositionType;
        const bool isRigid = name == kRigidName && type == kRigidType;
        if (!isPosition && !isRigid) return true; // The old server ignores unknown objects.
        response.push_back('u');
        appendObjectId(response, isPosition ? kPositionName : kRigidName,
                       isPosition ? kPositionType : kRigidType, m_revision);
        if (isPosition) {
            const auto& markers = d_trackedMarkers.getValue();
            appendInt(response, static_cast<std::int32_t>(markers.size()));
            for (const auto& marker : markers)
                for (int k = 0; k < 3; ++k) appendDouble(response, marker[k]);
        } else {
            const auto& rigids = d_trackedRigidMarkers.getValue();
            appendInt(response, static_cast<std::int32_t>(rigids.size()));
            for (const auto& rigid : rigids) {
                const auto& center = rigid.getCenter();
                const auto& rotation = rigid.getOrientation();
                for (int k = 0; k < 3; ++k) appendDouble(response, center[k]);
                for (int k = 0; k < 4; ++k) appendDouble(response, rotation[k]);
            }
        }
        return queueFrame(client, response);
    }
    bool readRequests(Client& client) {
        char buffer[8192];
        for (;;) {
            const ssize_t count = ::recv(client.fd, buffer, sizeof(buffer), MSG_DONTWAIT);
            if (count == 0) return false;
            if (count < 0) {
                if (errno == EINTR) continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                return false;
            }
            if (client.incoming.size() + static_cast<std::size_t>(count) > kMaxBuffered)
                return false;
            client.incoming.append(buffer, static_cast<std::size_t>(count));
        }
        for (;;) {
            if (client.incoming.size() < sizeof(std::int32_t)) break;
            std::int32_t size = 0;
            std::memcpy(&size, client.incoming.data(), sizeof(size));
            if (size < 1 || static_cast<std::size_t>(size) > kMaxFrame) return false;
            const std::size_t frameSize = sizeof(size) + static_cast<std::size_t>(size);
            if (client.incoming.size() < frameSize) break;
            std::string request = client.incoming.substr(sizeof(size), static_cast<std::size_t>(size));
            client.incoming.erase(0, frameSize);
            if (!serviceRequest(client, request)) return false;
        }
        return true;
    }
    bool flushReplies(Client& client) {
        while (!client.outgoing.empty()) {
            const ssize_t count = ::send(client.fd, client.outgoing.data(),
                                         client.outgoing.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
            if (count < 0) {
                if (errno == EINTR) continue;
                return errno == EAGAIN || errno == EWOULDBLOCK;
            }
            if (count == 0) return false;
            client.outgoing.erase(0, static_cast<std::size_t>(count));
        }
        return true;
    }
    bool ensureListening() {
        if (m_listener >= 0) return true;
        const int port = d_port.getValue();
        if (port <= 0 || port > 65535) return false;
        int socket = ::socket(AF_INET, SOCK_STREAM, 0);
        if (socket < 0) return false;
        int reuse = 1;
        ::setsockopt(socket, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(static_cast<std::uint16_t>(port));
        if (::bind(socket, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0 ||
            ::listen(socket, 8) != 0) { ::close(socket); return false; }
        const int flags = ::fcntl(socket, F_GETFL, 0);
        if (flags >= 0) ::fcntl(socket, F_SETFL, flags | O_NONBLOCK);
        m_listener = socket;
        return true;
    }
    void acceptClients() {
        for (;;) {
            int client = ::accept(m_listener, nullptr, nullptr);
            if (client < 0) {
                if (errno == EINTR) continue;
                break;
            }
            const int flags = ::fcntl(client, F_GETFL, 0);
            if (flags >= 0) ::fcntl(client, F_SETFL, flags | O_NONBLOCK);
            m_clients.emplace_back(client);
        }
    }
    int m_listener = -1;
    std::int32_t m_revision = -1;
    std::vector<Client> m_clients;
};

// Native counterpart to the legacy NetworkPlugin SceneReceiver.
// The wire format matches OptiTrackSceneStreamer: native int32 frame length,
// zero-terminated object names/types and binary double arrays. Network I/O
// is activated ONLY by an explicit signal; all operations are nonblocking.
class OptiTrackSceneReceiver final : public core::SimpleTaskNode,
                                     public core::TaskInput_OnAnySignal {
public:
    using Rigid = core::Rigid<3, double>::Coord;
    core::Params<std::string> p_host;
    core::Params<int> p_port;
    core::DataLinkOut<std::vector<Vec3d>> d_trackedMarkers;
    core::DataLinkOut<std::vector<Rigid>> d_trackedRigidMarkers;
    core::DataOut<bool> d_connected;

    OptiTrackSceneReceiver()
        : core::TaskInput_OnAnySignal("signal", "Poll historical TCP SceneReceiver protocol")
        , p_host(_init(std::string("127.0.0.1"), "host", "IPv4 address of original scene streamer"))
        , p_port(_init(1234, "port", "Original TCP SceneStreamer port"))
        , d_trackedMarkers(_init("trackedMarkers", "Genuine remote marker positions"))
        , d_trackedRigidMarkers(_init("trackedRigidMarkers", "Genuine remote rigid-body poses"))
        , d_connected(_init(false, "connected", "Connection established")) {}

    // RootContext may already have detached or destroyed graph data links
    // before invoking node destructors. During destruction, release only the
    // operating-system socket: publishing DataOut values here can dereference
    // invalid graph state and crash the native scene runner.
    ~OptiTrackSceneReceiver() override {
        if (m_socket >= 0) ::close(m_socket);
    }

    static const char* getDescription() {
        return "Nonblocking client for historical SOFA SceneReceiver marker and rigid-body data; triggered only by an explicit signal";
    }

    void on_any_signal() override {
        if (m_socket < 0 && !connectNonblocking()) return;
        if (m_connecting) {
            pollfd pfd{};
            pfd.fd = m_socket;
            pfd.events = POLLOUT;
            if (::poll(&pfd, 1, 0) <= 0) return;
            int error = 0;
            socklen_t n = sizeof(error);
            if (::getsockopt(m_socket, SOL_SOCKET, SO_ERROR, &error, &n) < 0 || error != 0) {
                disconnect();
                return;
            }
            m_connecting = false;
            d_connected.setValue(true);
        }
        if (m_pendingReplies == 0 && m_outgoing.empty()) {
            queueUpdate("optitrack", "NetworkPosition");
            queueUpdate("rigid", "NetworkRigid");
            m_pendingReplies = 2;
        }
        while (!m_outgoing.empty()) {
            const ssize_t count = ::send(m_socket, m_outgoing.data(), m_outgoing.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
            if (count < 0) {
                if (errno == EINTR) continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                disconnect(); return;
            }
            if (count == 0) { disconnect(); return; }
            m_outgoing.erase(0, static_cast<std::size_t>(count));
        }
        char buffer[8192];
        for (;;) {
            const ssize_t count = ::recv(m_socket, buffer, sizeof(buffer), MSG_DONTWAIT);
            if (count == 0) { disconnect(); return; }
            if (count < 0) {
                if (errno == EINTR) continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                disconnect(); return;
            }
            if (m_incoming.size() + static_cast<std::size_t>(count) > kMaxBuffer) {
                disconnect(); return;
            }
            m_incoming.append(buffer, static_cast<std::size_t>(count));
        }
        while (m_incoming.size() >= sizeof(std::int32_t)) {
            std::int32_t size = 0;
            std::memcpy(&size, m_incoming.data(), sizeof(size));
            if (size <= 0 || static_cast<std::size_t>(size) > kMaxFrame) {
                disconnect(); return;
            }
            const std::size_t total = sizeof(size) + static_cast<std::size_t>(size);
            if (m_incoming.size() < total) break;
            const std::string packet = m_incoming.substr(sizeof(size), static_cast<std::size_t>(size));
            m_incoming.erase(0, total);
            if (!readReply(packet)) { disconnect(); return; }
        }
    }

private:
    static constexpr std::size_t kMaxFrame = 4 * 1024 * 1024;
    static constexpr std::size_t kMaxBuffer = 8 * 1024 * 1024;
    int m_socket = -1;
    bool m_connecting = false;
    int m_pendingReplies = 0;
    std::string m_incoming;
    std::string m_outgoing;

    static void appendInt(std::string& dst, std::int32_t value) {
        dst.append(reinterpret_cast<const char*>(&value), sizeof(value));
    }
    static bool readInt(const std::string& src, std::size_t& pos, std::int32_t& value) {
        if (pos + sizeof(value) > src.size()) return false;
        std::memcpy(&value, src.data() + pos, sizeof(value));
        pos += sizeof(value);
        return true;
    }
    static bool readDouble(const std::string& src, std::size_t& pos, double& value) {
        if (pos + sizeof(value) > src.size()) return false;
        std::memcpy(&value, src.data() + pos, sizeof(value));
        pos += sizeof(value);
        return std::isfinite(value);
    }
    static bool readString(const std::string& src, std::size_t& pos, std::string& value) {
        const auto end = src.find('\0', pos);
        if (end == std::string::npos) return false;
        value.assign(src, pos, end - pos);
        pos = end + 1;
        return true;
    }
    void queueUpdate(const char* name, const char* type) {
        std::string payload("update");
        payload.push_back('\0');
        payload += name; payload.push_back('\0');
        payload += type; payload.push_back('\0');
        payload.push_back('\0');
        appendInt(m_outgoing, static_cast<std::int32_t>(payload.size()));
        m_outgoing += payload;
    }
    bool connectNonblocking() {
        const int port = p_port.getValue();
        if (port <= 0 || port > 65535) return false;
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(static_cast<std::uint16_t>(port));
        if (::inet_pton(AF_INET, p_host.getValue().c_str(), &address.sin_addr) != 1) return false;
        m_socket = ::socket(AF_INET, SOCK_STREAM, 0);
        if (m_socket < 0) return false;
        const int flags = ::fcntl(m_socket, F_GETFL, 0);
        if (flags < 0 || ::fcntl(m_socket, F_SETFL, flags | O_NONBLOCK) < 0) {
            disconnect(); return false;
        }
        if (::connect(m_socket, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0) {
            d_connected.setValue(true);
            return true;
        }
        if (errno == EINPROGRESS) {
            m_connecting = true;
            return true;
        }
        disconnect();
        return false;
    }
    bool readReply(const std::string& packet) {
        if (packet.empty() || packet[0] != 'u') return false;
        std::size_t pos = 1;
        std::string name, type, templ;
        std::int32_t revision = 0, count = 0;
        if (!readString(packet, pos, name) || !readString(packet, pos, type) ||
            !readString(packet, pos, templ) || !readInt(packet, pos, revision) ||
            !readInt(packet, pos, count) || count < 0 || count > 50000 || !templ.empty()) return false;
        if (name == "optitrack" && type == "NetworkPosition") {
            if (packet.size() - pos != static_cast<std::size_t>(count) * 3 * sizeof(double)) return false;
            std::vector<Vec3d> markers;
            markers.reserve(static_cast<std::size_t>(count));
            for (int i = 0; i < count; ++i) {
                double xyz[3];
                for (double& value : xyz) if (!readDouble(packet, pos, value)) return false;
                markers.emplace_back(xyz[0], xyz[1], xyz[2]);
            }
            d_trackedMarkers.setValue(markers);
        } else if (name == "rigid" && type == "NetworkRigid") {
            if (packet.size() - pos != static_cast<std::size_t>(count) * 7 * sizeof(double)) return false;
            std::vector<Rigid> rigids;
            rigids.reserve(static_cast<std::size_t>(count));
            for (int i = 0; i < count; ++i) {
                double pose[7];
                for (double& value : pose) if (!readDouble(packet, pos, value)) return false;
                const double norm = std::sqrt(pose[3]*pose[3] + pose[4]*pose[4] +
                                              pose[5]*pose[5] + pose[6]*pose[6]);
                if (!std::isfinite(norm) || norm < 1e-12) return false;
                rigids.emplace_back(Vec3d(pose[0], pose[1], pose[2]),
                    Quatd(pose[3]/norm, pose[4]/norm, pose[5]/norm, pose[6]/norm));
            }
            d_trackedRigidMarkers.setValue(rigids);
        } else return false;
        if (m_pendingReplies > 0) --m_pendingReplies;
        return true;
    }
    void disconnect() {
        if (m_socket >= 0) ::close(m_socket);
        m_socket = -1;
        m_connecting = false;
        m_pendingReplies = 0;
        m_incoming.clear();
        m_outgoing.clear();
        d_connected.setValue(false);
        d_trackedMarkers.setValue(std::vector<Vec3d>{});
        d_trackedRigidMarkers.setValue(std::vector<Rigid>{});
    }
};

} // namespace assist::optitrack
