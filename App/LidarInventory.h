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
inline constexpr int kMaxMmWave = 2;
inline bool canAddMmWave(const QJsonArray& devices) {
    return mmWaveCount(devices) < kMaxMmWave;
}
// MR76 on one CAN interface must have unique Sensor IDs. Different interfaces
// have separate CAN address spaces and may reuse the same ID.
inline bool mmWaveHasBusIdConflict(const QJsonArray& devices,
                                 const QJsonObject& candidate,
                                 const QString& ignoreDeviceId = {}) {
    if (!isMmWave(candidate)) return false;
    for (const auto& value : devices) {
        const auto existing = value.toObject();
        if (!isMmWave(existing) ||
            (!ignoreDeviceId.isEmpty() && existing.value("id").toString() == ignoreDeviceId))
            continue;
        if (existing.value("can_interface").toString() == candidate.value("can_interface").toString() &&
            existing.value("sensor_id").toInt() == candidate.value("sensor_id").toInt())
            return true;
    }
    return false;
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
