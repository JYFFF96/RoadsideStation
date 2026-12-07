#pragma once
// RoboSense Helios 16 / "20231106_Helios16_CN V1.1", sections 2.5.3 and 4.4,
// appendices C.15/C.16. The Fairy 48 parser is intentionally separate.
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace helios16 {
constexpr std::size_t kPacketSize = 1248;
constexpr std::size_t kHeaderSize = 42;
constexpr std::size_t kBlockSize = 100;
constexpr std::size_t kBlockCount = 12;
constexpr std::size_t kChannelsPerBlock = 32;
constexpr std::size_t kLasers = 16;
constexpr float kDistanceUnitMeters = 0.0025f;
constexpr float kPi = 3.14159265358979323846f;

inline std::uint16_t u16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>((static_cast<unsigned>(p[0]) << 8) | p[1]);
}
inline std::uint32_t u32(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) << 24 |
           static_cast<std::uint32_t>(p[1]) << 16 |
           static_cast<std::uint32_t>(p[2]) << 8 | p[3];
}
inline float wrapDegrees(float v) {
    v = std::fmod(v, 360.0f);
    return v < 0 ? v + 360.0f : v;
}
inline float halfway(float a, float b) {
    return wrapDegrees(a + wrapDegrees(b - a) * 0.5f);
}

enum class ReturnMode : std::uint8_t {
    Dual = 0x00, Strongest = 0x04, Last = 0x05, First = 0x06
};
inline bool validMode(std::uint8_t mode) {
    return mode == 0x00 || mode == 0x04 || mode == 0x05 || mode == 0x06;
}
struct Calibration {
    std::array<float, kLasers> verticalDegrees{};
    std::array<float, kLasers> horizontalDegrees{};
    bool fromDifop = false;

    static Calibration nominal() {
        Calibration cal;
        // Appendix E: channel 1 is +15 degrees, channel 16 is -15 degrees.
        for (std::size_t i = 0; i < kLasers; ++i)
            cal.verticalDegrees[i] = 15.0f - 2.0f * static_cast<float>(i);
        return cal; // Only for diagnostic preview, NOT a factory calibration.
    }
};
struct DeviceInfo {
    std::array<std::uint8_t, 4> sourceIp{};
    std::array<std::uint8_t, 4> targetIp{};
    std::uint16_t msopPort = 0;
    std::uint16_t difopPort = 0;
    ReturnMode mode = ReturnMode::Strongest;
    Calibration calibration = Calibration::nominal();
};

inline bool signedAngle(const std::uint8_t* p, float& degrees) {
    if (p[0] != 0 && p[0] != 1) return false;
    degrees = (p[0] == 1 ? -1.0f : 1.0f) * (static_cast<float>(u16(p + 1)) * 0.01f);
    return true;
}

inline bool parseDifop(const std::uint8_t* d, std::size_t len, DeviceInfo& out) {
    constexpr std::uint8_t magic[8]{0xA5,0xFF,0x00,0x5A,0x11,0x11,0x55,0x55};
    if (!d || len != kPacketSize || d[1246] != 0x0f || d[1247] != 0xf0)
        return false;
    for (std::size_t i = 0; i < 8; ++i)
        if (d[i] != magic[i]) return false;
    if (!validMode(d[300])) return false;

    DeviceInfo parsed;
    for (std::size_t i = 0; i < 4; ++i) {
        parsed.sourceIp[i] = d[10 + i];
        parsed.targetIp[i] = d[14 + i];
    }
    parsed.msopPort = u16(d + 24);
    parsed.difopPort = u16(d + 28);
    parsed.mode = static_cast<ReturnMode>(d[300]);
    // 16 channels x 3 bytes; sign byte + big-endian hundredths of degree.
    for (std::size_t ch = 0; ch < kLasers; ++ch) {
        if (!signedAngle(d + 468 + ch * 3, parsed.calibration.verticalDegrees[ch]) ||
            !signedAngle(d + 564 + ch * 3, parsed.calibration.horizontalDegrees[ch]))
            return false;
        // Reject obviously invalid calibration bytes rather than rendering a broken cloud.
        if (std::abs(parsed.calibration.verticalDegrees[ch]) > 90.0f ||
            std::abs(parsed.calibration.horizontalDegrees[ch]) > 180.0f)
            return false;
    }
    parsed.calibration.fromDifop = true;
    out = parsed;
    return true;
}

struct Sample {
    std::uint8_t channel = 0; // 0-15
    std::uint8_t returnIndex = 0; // 0/1 for dual-return; single-return always 0
    float azimuthDegrees = 0;
    float distanceMeters = 0;
    std::uint8_t intensity = 0;
};
struct MsopPacket {
    std::uint32_t packetCount = 0;
    std::array<std::uint8_t, 10> timestamp{};
    std::vector<Sample> samples;
};

// DIFOP must be received to distinguish the two echo arrangements correctly.
// Dual: channels 0..15 and 16..31 share azimuth and represent two echoes.
// Single: channels 16..31 represent the next firing, with interpolated azimuth.
inline bool parseMsop(const std::uint8_t* d, std::size_t len,
                      ReturnMode mode, MsopPacket& out) {
    if (!d || len != kPacketSize || !validMode(static_cast<std::uint8_t>(mode)))
        return false;
    if (u32(d) != 0x55aa055aU || d[31] != 0x06 || d[32] != 0x03 ||
        d[1246] != 0x00 || d[1247] != 0xff)
        return false;
    std::array<float, kBlockCount> az{};
    for (std::size_t i = 0; i < kBlockCount; ++i) {
        const std::size_t offset = kHeaderSize + kBlockSize * i;
        if (u16(d + offset) != 0xffee || u16(d + offset + 2) >= 36000)
            return false;
        az[i] = u16(d + offset + 2) * 0.01f;
    }
    MsopPacket packet;
    packet.packetCount = u32(d + 12);
    for (std::size_t i = 0; i < packet.timestamp.size(); ++i)
        packet.timestamp[i] = d[20 + i];
    packet.samples.reserve(kBlockCount * kChannelsPerBlock);
    for (std::size_t block = 0; block < kBlockCount; ++block) {
        const std::size_t base = kHeaderSize + kBlockSize * block;
        float laterAzimuth = az[block];
        if (mode != ReturnMode::Dual) {
            // Last block extrapolates half of previous block's azimuth delta.
            if (block + 1 < kBlockCount)
                laterAzimuth = halfway(az[block], az[block + 1]);
            else if (block > 0)
                laterAzimuth = wrapDegrees(az[block] +
                                  wrapDegrees(az[block] - az[block-1]) * 0.5f);
        }
        for (std::size_t ch = 0; ch < kChannelsPerBlock; ++ch) {
            const std::size_t pos = base + 4 + 3 * ch;
            const std::uint16_t raw = u16(d + pos);
            if (raw == 0) continue;
            const bool second = ch >= kLasers;
            packet.samples.push_back({
                static_cast<std::uint8_t>(ch % kLasers),
                static_cast<std::uint8_t>(mode == ReturnMode::Dual && second ? 1 : 0),
                second ? laterAzimuth : az[block],
                raw * kDistanceUnitMeters, d[pos + 2]
            });
        }
    }
    out = std::move(packet);
    return true;
}

struct PointXYZI {
    float x = 0, y = 0, z = 0;
    float intensity = 0;
    std::uint8_t channel = 0;
    std::uint8_t returnIndex = 0;
};

// Manual §2.5.1: x=r*cos(w)*sin(a)+R*cos(a)
//                y=r*cos(w)*cos(a)+R*sin(a), z=r*sin(w).
// R is the sensor's optical-center radial offset (meters). The supplied
// manual does not specify a numeric R: default 0 is an approximation.
inline PointXYZI toXYZ(const Sample& sample, const Calibration& cal,
                       float opticalCenterRadiusMeters = 0.0f) {
    const std::size_t ch = sample.channel;
    const float w = cal.verticalDegrees[ch] * kPi / 180.0f;
    const float a = wrapDegrees(sample.azimuthDegrees +
                               cal.horizontalDegrees[ch]) * kPi / 180.0f;
    const float horizontal = sample.distanceMeters * std::cos(w);
    return {
        horizontal * std::sin(a) + opticalCenterRadiusMeters * std::cos(a),
        horizontal * std::cos(a) + opticalCenterRadiusMeters * std::sin(a),
        sample.distanceMeters * std::sin(w),
        static_cast<float>(sample.intensity),
        sample.channel, sample.returnIndex
    };
}
inline std::vector<PointXYZI> decodeXYZ(const MsopPacket& packet,
                                         const Calibration& cal,
                                         float opticalCenterRadiusMeters = 0.0f) {
    std::vector<PointXYZI> points;
    points.reserve(packet.samples.size());
    for (const Sample& s : packet.samples)
        points.push_back(toXYZ(s, cal, opticalCenterRadiusMeters));
    return points;
}
} // namespace helios16
