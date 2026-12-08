#pragma once
#include <QJsonArray>
#include <QJsonObject>
#include <QString>

// One physical LiDAR is supported per local RoadsideStation installation.
namespace LidarInventory {
inline bool isLidar(const QJsonObject& device) {
    return device.value("type").toString() == QStringLiteral("激光雷达");
}
inline int firstLidarIndex(const QJsonArray& devices) {
    for (int i = 0; i < devices.size(); ++i)
        if (isLidar(devices.at(i).toObject())) return i;
    return -1;
}
inline int lidarCount(const QJsonArray& devices) {
    int count = 0;
    for (const auto& entry : devices)
        if (isLidar(entry.toObject())) ++count;
    return count;
}
inline bool isMmWave(const QJsonObject& device) {
    return device.value("type").toString() == QStringLiteral("毫米波雷达");
}
inline int mmWaveCount(const QJsonArray& devices) {
    int count = 0;
    for (const auto& entry : devices)
        if (isMmWave(entry.toObject())) ++count;
    return count;
}
inline int cameraCount(const QJsonArray& devices) {
    int count = 0;
    for (const auto& entry : devices)
        if (entry.toObject().value("type").toString() == QStringLiteral("摄像机")) ++count;
    return count;
}
inline bool canAddLidar(const QJsonArray& devices) {
    return firstLidarIndex(devices) == -1;
}
} // namespace LidarInventory
