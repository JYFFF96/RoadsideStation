#include <QApplication>
#ifdef Q_OS_UNIX
#include <csignal>
#endif
#include <QDockWidget>
#include <QMainWindow>
#include "FairyMonitorWindow.h"
#include "CameraWidget.h"

int main(int argc, char** argv) {
#ifdef Q_OS_UNIX
    // A Python inference worker may exit while Qt still has queued stdin data.
    // Prevent an ordinary closed pipe from terminating the GUI with SIGPIPE.
    std::signal(SIGPIPE, SIG_IGN);
#endif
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
