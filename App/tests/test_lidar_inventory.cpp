#ifdef NDEBUG
#undef NDEBUG
#endif
#include "LidarInventory.h"
#include <QCoreApplication>
#include <cassert>
#include <iostream>

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QJsonArray items;
    assert(LidarInventory::canAddLidar(items));
    assert(LidarInventory::lidarCount(items) == 0);
    items.append(QJsonObject{{"type", "摄像机"}, {"name", "cam1"}});
    items.append(QJsonObject{{"type", "摄像机"}, {"name", "cam2"}});
    assert(LidarInventory::cameraCount(items) == 2);
    assert(LidarInventory::canAddLidar(items));
    items.append(QJsonObject{{"type", "激光雷达"}, {"model", "Helios16"}});
    assert(LidarInventory::firstLidarIndex(items) == 2);
    assert(LidarInventory::lidarCount(items) == 1);
    assert(!LidarInventory::canAddLidar(items));
    assert(LidarInventory::cameraCount(items) == 2);
    items[2] = QJsonObject{{"type", "激光雷达"}, {"model", "Fairy48"}};
    assert(!LidarInventory::canAddLidar(items));
    items.removeAt(2);
    assert(LidarInventory::canAddLidar(items));
    assert(LidarInventory::cameraCount(items) == 2);
    std::cout << "Lidar single-device inventory tests passed\n";
}
