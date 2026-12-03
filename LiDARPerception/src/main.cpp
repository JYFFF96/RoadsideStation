#include <QApplication>
#include <QDockWidget>
#include <QMainWindow>
#include "FairyMonitorWindow.h"
#include "CameraWidget.h"

int main(int argc, char** argv) {
    QApplication application(argc, argv);
    application.setApplicationName("RoadsideStation");
    FairyMonitorWindow window;
    auto* cameraDock = new QDockWidget("摄像头 / RTSP", &window);
    cameraDock->setObjectName("CameraDock");
    cameraDock->setWidget(new CameraWidget(cameraDock));
    window.addDockWidget(Qt::RightDockWidgetArea, cameraDock);
    window.resize(1450, 750);
    window.show();
    return application.exec();
}
