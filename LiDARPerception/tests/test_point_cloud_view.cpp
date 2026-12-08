#ifdef NDEBUG
#undef NDEBUG
#endif
#include "PointCloudView.h"

#include <QApplication>
#include <QCoreApplication>
#include <QImage>
#include <cassert>
#include <iostream>

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);

    PointCloudView view;
    view.resize(720, 480);
    view.setModelLabel("Helios 16");
    view.setCalibrated(true);
    view.setCloud(QVector<CloudPointXYZI>{
        {10.f, 0.f, 2.f, 150.f},
        {0.f, 15.f, 0.f, 50.f},
        {2.f, -3.f, 0.5f, 200.f}
    });
    QImage calibrated = view.grab().toImage();
    assert(!calibrated.isNull());
    assert(calibrated.size() == QSize(720, 480));

    // Same widget type and the same X-forward/Y-left/Z-up coordinate frame
    // are used when the Fairy driver has only an uncalibrated flat sample.
    view.setModelLabel("Fairy 48");
    view.setCalibrated(false);
    view.setCloud(QVector<CloudPointXYZI>{
        {12.f, 0.f, 0.f, 100.f},
        {0.f, 8.f, 0.f, 90.f}
    });
    QImage preview = view.grab().toImage();
    assert(!preview.isNull());
    assert(preview.size() == calibrated.size());
    std::cout << "Shared PointCloudView rendering smoke test passed\n";
    return 0;
}
