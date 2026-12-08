#ifdef NDEBUG
#undef NDEBUG
#endif
#include "MmWaveDeviceDialog.h"
#include "LidarInventory.h"
#include <QApplication>
#include <QJsonArray>
#include <QJsonObject>
#include <cassert>
#include <iostream>

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    QJsonArray devices{
        QJsonObject{{"type", "摄像机"}, {"name", "camera"}},
        QJsonObject{{"type", "激光雷达"}, {"model", "Helios16"}}
    };
    assert(LidarInventory::cameraCount(devices) == 1);
    assert(LidarInventory::lidarCount(devices) == 1);
    assert(LidarInventory::mmWaveCount(devices) == 0);

    MmWaveDeviceDialog dialog;
    QJsonObject radar = dialog.deviceObject();
    assert(radar.value("type").toString() == QStringLiteral("毫米波雷达"));
    assert(radar.value("model").toString() == QStringLiteral("MR76"));
    assert(radar.value("can_interface").toString() == QStringLiteral("can0"));
    assert(radar.value("baud_rate").toInt() == 500000);
    assert(radar.value("sensor_id").toInt() == 0);
    assert(radar.value("can_channel").toInt() == 0);
    devices.append(radar);
    assert(LidarInventory::cameraCount(devices) == 1);
    assert(LidarInventory::lidarCount(devices) == 1);
    assert(LidarInventory::mmWaveCount(devices) == 1);
    assert(LidarInventory::canAddMmWave(devices));
    QJsonObject second = radar;
    second["name"] = "毫米波雷达2";
    second["sensor_id"] = 1;
    second["id"] = "mr76-b";
    assert(!LidarInventory::mmWaveHasBusIdConflict(devices, second));
    QJsonObject duplicate = second;
    duplicate["sensor_id"] = 0;
    assert(LidarInventory::mmWaveHasBusIdConflict(devices, duplicate));
    devices.append(second);
    assert(LidarInventory::mmWaveCount(devices) == 2);
    assert(!LidarInventory::canAddMmWave(devices));
    assert(LidarInventory::cameraCount(devices) == 1);
    assert(LidarInventory::lidarCount(devices) == 1);
    assert(!LidarInventory::mmWaveHasBusIdConflict(devices, second, "mr76-b"));
    devices.removeAt(devices.size()-1);
    assert(LidarInventory::canAddMmWave(devices));

    QJsonObject edit = radar;
    edit["name"] = "路侧雷达-A";
    edit["baud_rate"] = 250000;
    edit["sensor_id"] = 5;
    edit["height_m"] = 4.6;
    edit["yaw_deg"] = -25.0;
    edit["latitude"] = "36.1250026";
    edit["longitude"] = "120.4511276";
    MmWaveDeviceDialog updated(nullptr, edit);
    const auto saved = updated.deviceObject();
    assert(saved.value("name").toString() == "路侧雷达-A");
    assert(saved.value("baud_rate").toInt() == 250000);
    assert(saved.value("sensor_id").toInt() == 5);
    assert(saved.value("height_m").toDouble() == 4.6);
    assert(saved.value("yaw_deg").toDouble() == -25.0);

    std::cout << "MR76 device dialog and inventory tests passed\n";
    return 0;
}
