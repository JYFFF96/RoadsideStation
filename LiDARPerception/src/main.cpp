#include <QApplication>
#include <csignal>
#include "RoadsideMainWindow.h"

int main(int argc, char** argv) {
#ifdef Q_OS_UNIX
    // A stopped Python model process must not terminate the Qt GUI.
    std::signal(SIGPIPE, SIG_IGN);
#endif
    QApplication application(argc, argv);
    application.setApplicationName("RoadsideStation");
    application.setOrganizationName("RoadsideStation");
    RoadsideMainWindow window;
    window.show();
    return application.exec();
}
