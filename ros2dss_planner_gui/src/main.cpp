/*
 * Graphical interface of ros2dss_planner.
 *   planner_gui [system.yaml] [--offline] [--mission mission.yaml]
 * Without a system file, the last one is opened.
 */
#include <csignal>
#include <QCommandLineParser>
#include <QFileInfo>
#include <QSettings>
#include <QSocketNotifier>
#include <sys/socket.h>
#include <unistd.h>
#include <rclcpp/utilities.hpp>
#include "main_window.h"

namespace {
    int signal_pipe[2];
}

int main(int argc, char *argv[]) {
    // Those of ros2 run (--ros-args ...) are not for Qt
    auto arguments {rclcpp::remove_ros_arguments(argc, argv)};
    std::vector<char *> pointers;
    for (auto &a: arguments) pointers.push_back(a.data());
    int count {static_cast<int>(pointers.size())};
    pointers.push_back(nullptr);
    QApplication app {count, pointers.data()};
    QApplication::setOrganizationName("ros2dss");
    QApplication::setApplicationName("planner_gui");
    QApplication::setStyle("Fusion");

    QCommandLineParser parser;
    parser.setApplicationDescription(QObject::tr("Missions, schedules and Petri nets of ros2dss_planner"));
    parser.addHelpOption();
    parser.addPositionalArgument("system", QObject::tr("System file, the one given to planner.launch.py (default: the last one)"), "[system.yaml]");
    const QCommandLineOption offline {"offline", QObject::tr("Sandbox: plans and simulates without ROS")};
    const QCommandLineOption mission {"mission", QObject::tr("Mission to load"), "mission.yaml"};
    parser.addOptions({offline, mission});
    parser.process(app);

    gui::MainWindow window {!parser.isSet(offline)};
    // Ctrl-C in the terminal closes the window as its button does: a mission in progress is not forgotten
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, signal_pipe) == 0) {
        auto *notifier {new QSocketNotifier(signal_pipe[1], QSocketNotifier::Read, &window)};
        QObject::connect(notifier, &QSocketNotifier::activated, &window, [&window, notifier] {
            notifier->setEnabled(false);
            char c;
            if (read(signal_pipe[1], &c, 1) == 1) window.close();
            notifier->setEnabled(true);
        });
        std::signal(SIGINT, [](int) { const char c {1}; if (write(signal_pipe[0], &c, 1)) {} });
        std::signal(SIGTERM, [](int) { const char c {1}; if (write(signal_pipe[0], &c, 1)) {} });
    }
    window.show();
    const QString last {QSettings().value("system").toString()};
    if (!parser.positionalArguments().isEmpty()) window.open(parser.positionalArguments().first());
    else if (QFileInfo::exists(last)) window.open(last);
    if (parser.isSet(mission)) window.loadMission(parser.value(mission));
    return QApplication::exec();
}
