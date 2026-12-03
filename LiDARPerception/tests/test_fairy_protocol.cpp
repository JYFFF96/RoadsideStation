#include "FairyProtocol.h"

#include <array>
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>

int main() {
    std::array<std::uint8_t, fairy::kPacketBytes> bytes{};
    bytes[0] = 0x55; bytes[1] = 0xAA; bytes[2] = 0x05; bytes[3] = 0x5A;
    bytes[31] = 0x0A; bytes[32] = 0x02;
    bytes[15] = 0x01;
    for (std::size_t i = 0; i < fairy::kBlocksPerPacket; ++i) {
        const auto pos = fairy::kHeaderBytes + i * fairy::kBlockBytes;
        bytes[pos] = 0xFF; bytes[pos + 1] = 0xEE;
        bytes[pos + 2] = 0x79; bytes[pos + 3] = 0x46; // 310.46 degrees
    }
    bytes[46] = 0x04; bytes[47] = 0xEE; bytes[48] = 0x04; // 6.31 m, intensity 4
    fairy::MsopPacket msop;
    assert(fairy::parseMsop(bytes.data(), bytes.size(), msop));
    assert(msop.packetCounter == 1);
    assert(msop.measurements.size() == 1);
    assert(std::abs(msop.measurements[0].distanceMeters - 6.31f) < 0.0001f);
    assert(std::abs(msop.measurements[0].blockAzimuthDegrees - 310.46f) < 0.001f);
    assert(msop.measurements[0].intensity == 4);
    bytes[31] = 0;
    assert(!fairy::parseMsop(bytes.data(), bytes.size(), msop));

    std::array<std::uint8_t, fairy::kPacketBytes> difop{};
    const std::uint8_t signature[] = {0xA5,0xFF,0x00,0x5A,0x11,0x11,0x55,0x55};
    for (int i = 0; i < 8; ++i) difop[i] = signature[i];
    difop[24] = 0x1A; difop[25] = 0x2B; // 6699
    difop[28] = 0x1E; difop[29] = 0x6C; // 7788
    difop[1246] = 0x0F; difop[1247] = 0xF0;
    fairy::DifopPacket info;
    assert(fairy::parseDifop(difop.data(), difop.size(), info));
    assert(info.msopPort == 6699 && info.difopPort == 7788);
    difop[1247] = 0;
    assert(!fairy::parseDifop(difop.data(), difop.size(), info));
    std::cout << "Fairy protocol tests passed\n";
}
