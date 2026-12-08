#ifdef NDEBUG
#undef NDEBUG
#endif
#include "PointCloudView.h"

#include <QApplication>
#include <QCoreApplication>
#include <QImage>
#include <QMouseEvent>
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
    // The vertical drag must cross the horizon into a below-cloud view.
    // The old 10..85 degree clamp blocked this motion.
    QMouseEvent press(QEvent::MouseButtonPress, QPointF(200, 200),
                      QPointF(200, 200), Qt::LeftButton,
                      Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&view, &press);
    QMouseEvent drag(QEvent::MouseMove, QPointF(200, -150),
                     QPointF(200, -150), Qt::NoButton,
                     Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&view, &drag);
    const QImage below = view.grab().toImage();
    assert(!below.isNull());
    assert(below != preview);

    QMouseEvent release(QEvent::MouseButtonRelease, QPointF(200, -150),
                        QPointF(200, -150), Qt::LeftButton,
                        Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(&view, &release);
    QMouseEvent reset(QEvent::MouseButtonDblClick, QPointF(200, 200),
                      QPointF(200, 200), Qt::LeftButton,
                      Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&view, &reset);
    const QImage restored = view.grab().toImage();
    assert(restored == preview);

    std::cout << "Shared PointCloudView rendering smoke test passed\n";
    return 0;
}
