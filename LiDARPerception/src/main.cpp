#include <QApplication>
#include "FairyMonitorWindow.h"

int main(int argc, char** argv) {
    QApplication application(argc, argv);
    application.setApplicationName("RoadsideStation");
    FairyMonitorWindow window;
    window.show();
    return application.exec();
}
