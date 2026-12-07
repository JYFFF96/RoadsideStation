#include "CameraAddress.h"
#include <QCoreApplication>
#include <QJsonObject>
#include <QUrl>
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <iostream>

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    const QJsonObject oldHik{
        {"address", "192.168.1.6"}, {"port", 554},
        {"vendor", "HikvisionOld"}, {"username", "admin"},
        {"password", "special@pass:123"}
    };
    const QStringList urls = CameraAddress::fromDevice(oldHik);
    assert(urls.size() == 1);
    const QUrl parsed(urls.first());
    assert(parsed.isValid());
    assert(parsed.host() == "192.168.1.6");
    assert(parsed.userName() == "admin");
    assert(parsed.password() == "special@pass:123");
    assert(parsed.path() == "/h264/ch1/main/av_stream");

    auto updated = oldHik;
    updated["vendor"] = "HikvisionNew";
    assert(CameraAddress::fromDevice(updated).first().contains("/Streaming/Channels/101"));
    updated["vendor"] = "Dahua";
    assert(CameraAddress::fromDevice(updated).first().contains("channel=1&subtype=0"));
    updated["vendor"] = "Uniview";
    assert(CameraAddress::fromDevice(updated).first().contains("/media/video1"));
    updated["vendor"] = "Axis";
    assert(CameraAddress::fromDevice(updated).first().contains("/axis-media/media.amp"));
    updated["vendor"] = "Auto";
    assert(CameraAddress::fromDevice(updated).size() >= 5);

    updated["address"] = "rtsp://another:existing@10.0.0.8:8554/custom/stream";
    const QStringList direct = CameraAddress::fromDevice(updated);
    assert(direct.size() == 1);
    assert(QUrl(direct.first()).password() == "existing");
    assert(QUrl(direct.first()).port() == 8554);

    updated["address"] = "http://invalid/path";
    assert(CameraAddress::fromDevice(updated).isEmpty());
    std::cout << "Camera address tests passed\n";
}
