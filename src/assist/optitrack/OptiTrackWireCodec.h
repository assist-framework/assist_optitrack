#pragma once

// Historical SOFA NetworkPlugin wire format shared by the native OptiTrack
// SceneStreamer and SceneReceiver. Pure in-memory operations: this header
// never opens sockets, starts devices, or accesses the file system.
// Deliberately native-endian for compatibility with the original same-host
// protocol; this is NOT a portable cross-endian wire specification.
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

namespace assist::optitrack::wire {

inline constexpr std::size_t kMaxFrame = 4u * 1024u * 1024u;
inline constexpr std::size_t kMaxBuffered = 8u * 1024u * 1024u;

inline void appendInt(std::string& dst, std::int32_t value) {
    dst.append(reinterpret_cast<const char*>(&value), sizeof(value));
}

inline void appendDouble(std::string& dst, double value) {
    dst.append(reinterpret_cast<const char*>(&value), sizeof(value));
}

inline void appendString(std::string& dst, const std::string& value) {
    dst.append(value);
    dst.push_back('\0');
}

inline bool readInt(const std::string& src, std::size_t& pos, std::int32_t& value) {
    if (pos > src.size() || src.size() - pos < sizeof(value)) return false;
    std::memcpy(&value, src.data() + pos, sizeof(value));
    pos += sizeof(value);
    return true;
}

inline bool readDouble(const std::string& src, std::size_t& pos, double& value) {
    if (pos > src.size() || src.size() - pos < sizeof(value)) return false;
    std::memcpy(&value, src.data() + pos, sizeof(value));
    pos += sizeof(value);
    return std::isfinite(value);
}

inline bool readString(const std::string& src, std::size_t& pos, std::string& value) {
    if (pos > src.size()) return false;
    const auto end = src.find('\0', pos);
    if (end == std::string::npos) return false;
    value.assign(src, pos, end - pos);
    pos = end + 1;
    return true;
}

inline void appendObjectId(std::string& dst, const std::string& name,
                           const std::string& type, std::int32_t revision) {
    appendString(dst, name);
    appendString(dst, type);
    appendString(dst, ""); // Original non-templated SOFA object.
    appendInt(dst, revision);
}

inline bool queueFrame(std::string& outgoing, const std::string& payload) {
    if (payload.empty() || payload.size() > kMaxFrame ||
        outgoing.size() > kMaxBuffered ||
        payload.size() + sizeof(std::int32_t) > kMaxBuffered - outgoing.size())
        return false;
    appendInt(outgoing, static_cast<std::int32_t>(payload.size()));
    outgoing += payload;
    return true;
}

enum class FrameState { NeedMore, Ready, Invalid };

// Consume exactly one complete legacy int32-size-prefixed frame. A malformed
// length is an error; an incomplete network fragment must remain buffered.
inline FrameState takeFrame(std::string& incoming, std::string& payload) {
    if (incoming.size() < sizeof(std::int32_t)) return FrameState::NeedMore;
    std::int32_t length = 0;
    std::memcpy(&length, incoming.data(), sizeof(length));
    if (length <= 0 || static_cast<std::size_t>(length) > kMaxFrame)
        return FrameState::Invalid;
    const std::size_t total = sizeof(length) + static_cast<std::size_t>(length);
    if (incoming.size() < total) return FrameState::NeedMore;
    payload.assign(incoming, sizeof(length), static_cast<std::size_t>(length));
    incoming.erase(0, total);
    return FrameState::Ready;
}

} // namespace assist::optitrack::wire
