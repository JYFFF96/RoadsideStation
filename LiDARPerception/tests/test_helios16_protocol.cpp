#ifdef NDEBUG
#undef NDEBUG
#endif
#include "Helios16Protocol.h"
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
using namespace helios16;

static std::array<std::uint8_t, kPacketSize> msopFixture() {
    std::array<std::uint8_t, kPacketSize> d{};
    d[0]=0x55; d[1]=0xaa; d[2]=0x05; d[3]=0x5a;
    d[15]=0x15; d[31]=0x06; d[32]=0x03;
    d[1246]=0; d[1247]=0xff;
    for (std::size_t i=0; i<kBlockCount; ++i) {
        const auto o=kHeaderSize+i*kBlockSize;
        d[o]=0xff; d[o+1]=0xee;
        const auto az=static_cast<unsigned>((35900+200*i)%36000);
        d[o+2]=static_cast<std::uint8_t>(az >> 8);
        d[o+3]=static_cast<std::uint8_t>(az & 0xff);
    }
    // 320 * 0.0025m = 0.8m at first firing, channel 0.
    d[46]=0x01; d[47]=0x40; d[48]=88;
    // Second 16-channel group, channel 0.
    d[46+16*3]=0x01; d[47+16*3]=0x40; d[48+16*3]=99;
    return d;
}
static std::array<std::uint8_t,kPacketSize> difopFixture() {
    std::array<std::uint8_t,kPacketSize> d{};
    const std::uint8_t signature[]{0xa5,0xff,0,0x5a,0x11,0x11,0x55,0x55};
    for (int i=0;i<8;++i) d[i]=signature[i];
    d[10]=192; d[11]=168; d[12]=1; d[13]=200;
    d[24]=0x1a; d[25]=0x2b; // 6699
    d[28]=0x1e; d[29]=0x6c; // 7788
    d[300]=0x04; // strongest
    d[468]=0x00; d[469]=0x00; d[470]=0xe7; // vertical +2.31 degrees
    d[564]=0x01; d[565]=0x00; d[566]=0x04; // horizontal -0.04 degrees
    d[1246]=0x0f; d[1247]=0xf0;
    return d;
}
int main() {
    auto d = difopFixture();
    DeviceInfo info;
    assert(parseDifop(d.data(), d.size(), info));
    assert(info.sourceIp[0]==192 && info.msopPort==6699 && info.difopPort==7788);
    assert(info.calibration.fromDifop);
    assert(std::abs(info.calibration.verticalDegrees[0]-2.31f)<0.001f);
    assert(std::abs(info.calibration.horizontalDegrees[0]+0.04f)<0.001f);
    d[300]=0;
    assert(parseDifop(d.data(),d.size(),info));
    assert(info.mode==ReturnMode::Dual);
    d[468]=2; // invalid sign
    assert(!parseDifop(d.data(),d.size(),info));
    d=difopFixture(); d[1247]=0;
    assert(!parseDifop(d.data(),d.size(),info));

    auto m = msopFixture();
    MsopPacket p;
    assert(parseMsop(m.data(),m.size(),ReturnMode::Strongest,p));
    assert(p.packetCount==21);
    assert(p.samples.size()==2);
    assert(p.samples[0].channel==0 && p.samples[1].channel==0);
    assert(std::abs(p.samples[0].distanceMeters-0.8f)<0.0001f);
    assert(std::abs(p.samples[0].azimuthDegrees-359.0f)<0.01f);
    // Adjacent block wraps 359 -> 1 degrees. Second group interpolates to 0.
    assert(std::abs(p.samples[1].azimuthDegrees)<0.01f);
    assert(p.samples[1].returnIndex==0);

    MsopPacket dual;
    assert(parseMsop(m.data(),m.size(),ReturnMode::Dual,dual));
    assert(dual.samples[1].returnIndex==1);
    assert(std::abs(dual.samples[1].azimuthDegrees-359.0f)<0.01f);

    const auto xyz=decodeXYZ(p,Calibration::nominal());
    assert(xyz.size()==2);
    assert(std::abs(xyz[1].x)<0.001f);
    assert(xyz[1].y>0);
    assert(xyz[0].z>0);
    Calibration zero{};
    Sample sample; sample.distanceMeters=2.0f; sample.azimuthDegrees=90.0f;
    auto point=toXYZ(sample,zero,0.0f);
    assert(std::abs(point.x-2.0f)<0.001f);
    assert(std::abs(point.y)<0.001f);
    assert(std::abs(point.z)<0.001f);
    point=toXYZ(sample,zero,0.05f);
    assert(std::abs(point.y-0.05f)<0.001f);

    m[32]=0; assert(!parseMsop(m.data(),m.size(),ReturnMode::Strongest,p));
    std::cout << "Helios16 protocol tests passed\n";
}
