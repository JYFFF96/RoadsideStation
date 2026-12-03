#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <utility>

namespace fairy {

constexpr std::size_t kPacketBytes = 1248;
constexpr std::size_t kHeaderBytes = 42;
constexpr std::size_t kBlockBytes = 148;
constexpr std::size_t kBlocksPerPacket = 8;
constexpr std::size_t kChannels = 48;
constexpr float kDistanceResolutionMeters = 0.005f;

inline std::uint16_t be16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>((static_cast<unsigned>(p[0]) << 8U) | p[1]);
}
inline std::uint32_t be32(const std::uint8_t* p) {
    return (static_cast<std::uint32_t>(p[0]) << 24U)
         | (static_cast<std::uint32_t>(p[1]) << 16U)
         | (static_cast<std::uint32_t>(p[2]) << 8U)
         | static_cast<std::uint32_t>(p[3]);
}

struct Measurement {
    float distanceMeters = 0;
    std::uint8_t intensity = 0;
    std::uint8_t channel = 0;
    float blockAzimuthDegrees = 0;
};

struct MsopPacket {
    std::uint32_t packetCounter = 0;
    std::array<std::uint8_t, 10> timestamp{};
    std::vector<Measurement> measurements;
};

struct DifopPacket {
    std::array<std::uint8_t, 4> sourceIp{};
    std::array<std::uint8_t, 4> destinationIp{};
    std::uint16_t msopPort = 0;
    std::uint16_t difopPort = 0;
    std::uint8_t returnMode = 0;
    std::uint8_t syncStatus = 0;
};

inline bool parseMsop(const std::uint8_t* data, std::size_t len, MsopPacket& result) {
    if (!data || len != kPacketBytes) return false;
    if (be32(data) != 0x55AA055AU || data[31] != 0x0A || data[32] != 0x02)
        return false;
    for (std::size_t block = 0; block < kBlocksPerPacket; ++block) {
        const std::size_t offset = kHeaderBytes + block * kBlockBytes;
        if (be16(data + offset) != 0xFFEEU || be16(data + offset + 2) >= 36000U)
            return false;
    }

    MsopPacket parsed;
    parsed.packetCounter = be32(data + 12);
    for (std::size_t i = 0; i < parsed.timestamp.size(); ++i)
        parsed.timestamp[i] = data[20 + i];
    parsed.measurements.reserve(kBlocksPerPacket * kChannels);
    for (std::size_t block = 0; block < kBlocksPerPacket; ++block) {
        const std::size_t offset = kHeaderBytes + block * kBlockBytes;
        const float azimuth = static_cast<float>(be16(data + offset + 2)) / 100.0f;
        for (std::size_t channel = 0; channel < kChannels; ++channel) {
            const std::size_t pos = offset + 4 + channel * 3;
            const auto distanceBits = static_cast<std::uint16_t>(be16(data + pos) & 0x7FFFU);
            if (distanceBits == 0) continue;
            parsed.measurements.push_back({
                distanceBits * kDistanceResolutionMeters,
                data[pos + 2],
                static_cast<std::uint8_t>(channel),
                azimuth
            });
        }
    }
    result = std::move(parsed);
    return true;
}

inline bool parseDifop(const std::uint8_t* data, std::size_t len, DifopPacket& result) {
    constexpr std::uint8_t head[8]{0xA5,0xFF,0x00,0x5A,0x11,0x11,0x55,0x55};
    if (!data || len != kPacketBytes) return false;
    for (std::size_t i = 0; i < 8; ++i)
        if (data[i] != head[i]) return false;
    if (data[1246] != 0x0F || data[1247] != 0xF0) return false;
    DifopPacket parsed;
    for (std::size_t i = 0; i < 4; ++i) {
        parsed.sourceIp[i] = data[10 + i];
        parsed.destinationIp[i] = data[14 + i];
    }
    parsed.msopPort = be16(data + 24);
    parsed.difopPort = be16(data + 28);
    parsed.returnMode = data[300];
    parsed.syncStatus = data[302];
    result = parsed;
    return true;
}
} // namespace fairy
