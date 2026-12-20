// The window in the sandbox. With GUI_SCREENSHOTS=<directory>, its images are saved there
#include <functional>
#include <gtest/gtest.h>
#include <QAction>
#include <QElapsedTimer>
#include <QFile>
#include <QGraphicsItem>
#include <QLineEdit>
#include <QSettings>
#include <QTemporaryDir>
#include <QMenu>
#include <QScrollBar>
#include <QTest>
#include "main_window.h"
#include "sandbox_backend.h"

using namespace gui;

namespace {
    const QString examples {EXAMPLES};

    bool waitFor(const std::function<bool()> &condition, const int ms = 15000) {
        QElapsedTimer clock;
        clock.start();
        while (!condition()) {
            if (clock.elapsed() > ms) return false;
            QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        }
        return true;
    }

    void pause(const int ms) {
        waitFor([] { return false; }, ms);
    }

    void shot(QWidget &window, const QString &name) {
        if (const auto directory {qEnvironmentVariable("GUI_SCREENSHOTS")}; !directory.isEmpty()) {
            pause(100);
            window.grab().save(directory + "/" + name + ".png");
        }
    }

    size_t tokens(const MainWindow &window, const size_t robot, const std::string &place) {
        const auto nets {window.findChildren<NetView *>()};
        for (auto *net: nets) if (static_cast<size_t>(window.findChild<QTabWidget *>("nets")->indexOf(net)) == robot) {
            const auto system {loadSystem((examples + "/warehouse/system.yaml").toStdString())};
            return net->marking().value(system.robots[robot].module.placeIndex(place));
        }
        return 999;
    }

    struct Window : testing::Test {
        MainWindow window {false};
        SandboxBackend *sandbox {};

        void open(const QString &file, const Mission &mission) {
            window.resize(1400, 900);
            window.show();
            ASSERT_TRUE(window.open(examples + file));
            window.composer()->setMission(mission);
            ASSERT_TRUE(waitFor([this] { return window.composer()->valid(); }));
            sandbox = qobject_cast<SandboxBackend *>(window.backend());
            ASSERT_NE(sandbox, nullptr);
        }
        [[nodiscard]] size_t stepOf(const std::string &transition) const {
            const auto &steps {window.schedule()->execution().plan.steps};
            for (size_t i {}; i < steps.size(); ++i) if (steps[i].transition == transition) return i;
            return SIZE_MAX;
        }
    };
    const Mission delivery {{{"courier", GoalType::Final, "delivered"}, {"carrier", GoalType::Final, "at_base"}}, 0};
}

TEST_F(Window, PlansThenExecutesWithAFailure) {
    open("/warehouse/system_nav2.yaml", delivery);
    window.startPlan();
    ASSERT_TRUE(waitFor([this] { return !window.schedule()->execution().plan.steps.empty(); }));
    EXPECT_FALSE(window.backend()->missionActive());
    shot(window, "planned");
    const size_t handover {stepOf("handover_a")};
    ASSERT_NE(handover, SIZE_MAX);
    sandbox->setSpeed(1);
    window.startMission();
    ASSERT_TRUE(waitFor([this] { return window.backend()->missionActive() && !window.backend()->busy(); }));
    sandbox->setPlaying(false);
    for (int i {}; i < 3; ++i) sandbox->step();
    sandbox->setPlaying(true);
    pause(1200);
    shot(window, "executing");
    sandbox->setSpeed(20);
    sandbox->fail(handover);
    ASSERT_TRUE(waitFor([this] { return !window.backend()->missionActive(); }));
    EXPECT_EQ(window.schedule()->execution().replans, 1u);
    EXPECT_EQ(window.findChild<QTabWidget *>("plans")->count(), 2); // The first plan is kept
    EXPECT_NE(stepOf("handover_b"), SIZE_MAX);
    EXPECT_EQ(tokens(window, 1, "delivered"), 1u);
    EXPECT_EQ(tokens(window, 0, "at_base"), 1u);
    shot(window, "replanned");
    window.findChild<QTabWidget *>("plans")->setCurrentIndex(1);
    shot(window, "previous_plan");
}

TEST_F(Window, LoopsUntilTheLastLap) {
    if (!dss::ltlAvailable()) GTEST_SKIP();
    open("/patrol/system.yaml", {{{"guard_1", GoalType::Patrol, "lobby, archive"}, {"guard_2", GoalType::Patrol, "lab, storage"}}, 3});
    sandbox->setSpeed(20);
    window.startMission();
    ASSERT_TRUE(waitFor([this] { return window.schedule()->execution().laps == 1; }));
    shot(window, "patrol");
    ASSERT_TRUE(waitFor([this] { return !window.backend()->missionActive(); }));
    EXPECT_EQ(window.schedule()->execution().laps, 3u);
    EXPECT_GT(window.schedule()->execution().plan.period, 0);
}

TEST_F(Window, ExportsSchedules) {
    open("/warehouse/system.yaml", delivery);
    EXPECT_THROW(window.schedule()->exportTo("/tmp/nothing.svg"), std::runtime_error);
    window.startPlan();
    ASSERT_TRUE(waitFor([this] { return !window.schedule()->execution().plan.steps.empty(); }));
    QTemporaryDir directory;
    const QString target {qEnvironmentVariable("GUI_SCREENSHOTS", directory.path())};
    for (const auto &[name, start]: {std::pair {"/schedule.svg", "<?xml"}, {"/schedule.pdf", "%PDF"}}) {
        window.schedule()->exportTo(target + name);
        QFile file {target + name};
        ASSERT_TRUE(file.open(QIODevice::ReadOnly));
        const auto content {file.readAll()};
        EXPECT_TRUE(content.startsWith(start));
        EXPECT_GT(content.size(), 2000);
    }
    EXPECT_THROW(window.schedule()->exportTo("/nowhere/x.pdf"), std::runtime_error);
}

TEST_F(Window, FiresAndEditsByHand) {
    open("/warehouse/system.yaml", delivery);
    window.backend()->perform({0}, "go_shelf", false, true);
    EXPECT_EQ(tokens(window, 0, "at_shelf"), 1u);
    window.backend()->perform({0}, "handover_a", false, true); // Not enabled
    EXPECT_EQ(tokens(window, 0, "at_shelf"), 1u);
    window.backend()->setMarking(0, 0, 7);
    EXPECT_EQ(tokens(window, 0, "at_base"), 7u);
    sandbox->resetMarkings();
    EXPECT_EQ(tokens(window, 0, "at_base"), 1u);
    EXPECT_EQ(tokens(window, 0, "at_shelf"), 0u);
}

TEST_F(Window, MouseAndKeyboard) {
    open("/warehouse/system.yaml", delivery);
    auto *net {window.findChildren<NetView *>().front()};
    for (auto *n: window.findChildren<NetView *>()) if (n->isVisible()) net = n; // The one of the carrier
    const auto itemAt {[net](const QString &name) {
        for (auto *item: net->scene()->items()) if (item->toolTip() == name) return net->mapFromScene(item->pos());
        return QPoint();
    }};
    QTest::mouseClick(net->viewport(), Qt::LeftButton, {}, itemAt("pick")); // Not enabled
    pause(50);
    EXPECT_EQ(tokens(window, 0, "at_base"), 1u);
    QTest::mouseClick(net->viewport(), Qt::LeftButton, {}, itemAt("go_shelf"));
    ASSERT_TRUE(waitFor([this] { return tokens(window, 0, "at_shelf") == 1; }, 1000));

    const double scale {net->transform().m11()}; // Tokens are moving: they do not change the size of the net
    net->fit();
    EXPECT_DOUBLE_EQ(net->transform().m11(), scale);

    // Completion: the places, then Enter
    window.composer()->setMission({{{"carrier", GoalType::Final, ""}}, 0});
    EXPECT_FALSE(window.composer()->valid());
    pause(50); // The row is shown
    auto *edit {[this] {
        for (auto *e: window.findChildren<ExpressionEdit *>()) if (e->isVisible()) return e;
        return static_cast<ExpressionEdit *>(nullptr);
    }()};
    ASSERT_NE(edit, nullptr);
    edit->setFocus();
    QTest::keyClicks(edit, "at_ba");
    auto *popup {QApplication::activePopupWidget()};
    ASSERT_NE(popup, nullptr);
    QTest::keyClick(popup, Qt::Key_Return);
    EXPECT_EQ(edit->text(), "at_base");
    EXPECT_TRUE(window.composer()->valid());
    QTest::keyClicks(edit, " && go_s"); // A transition is not proposed for a condition
    EXPECT_EQ(QApplication::activePopupWidget(), nullptr);

    window.composer()->setMission(delivery);
    window.startPlan();
    ASSERT_TRUE(waitFor([this] { return !window.schedule()->execution().plan.steps.empty(); }));
    qobject_cast<GanttScene *>(window.schedule()->scene())->showPredecessors(stepOf("handover_a"), true);
    shot(window, "predecessors");
}

TEST_F(Window, ProposesTheMissionsOfTheSystem) {
    open("/assembly_cell/system.yaml", {{{"supplier", GoalType::Final, "at_store"}}, 0});
    auto *menu {window.findChild<QMenu *>("missions")};
    ASSERT_NE(menu, nullptr);
    emit menu->aboutToShow();
    ASSERT_EQ(menu->actions().size(), 8);
    for (auto *action: menu->actions()) if (action->text() == "production") action->trigger();
    EXPECT_EQ(window.composer()->mission(), (Mission {{{"shipper", GoalType::Patrol, "unload"}}, 0}));
    EXPECT_TRUE(waitFor([this] { return window.composer()->valid(); }));
}

TEST_F(Window, ScheduleFitsInTheWindow) {
    open("/assembly_cell/system.yaml", {{{"shipper", GoalType::Ltl, "F unload"}, {"supplier", GoalType::Final, "at_store"}}, 0});
    window.startPlan();
    ASSERT_TRUE(waitFor([this] { return !window.schedule()->execution().plan.steps.empty(); }));
    auto *view {window.schedule()};
    for (const QSize size: {QSize(1240, 1080), QSize(1400, 900), QSize(1100, 800), QSize(1900, 1000)}) {
        SCOPED_TRACE(QString("%1x%2").arg(size.width()).arg(size.height()).toStdString());
        window.resize(size);
        pause(50);
        EXPECT_EQ(view->horizontalScrollBar()->maximum(), 0);
        if (size.height() > 800) { // Otherwise, the lanes would be too thin
            EXPECT_EQ(view->verticalScrollBar()->maximum(), 0);
        }
        shot(window, QString("fit_%1").arg(size.width()));
    }
    view->zoom(2); // Then the lanes can be scrolled, but still not vertically
    pause(50);
    EXPECT_GT(view->horizontalScrollBar()->maximum(), 0);
    EXPECT_EQ(view->verticalScrollBar()->maximum(), 0);
    view->zoom(0);
    pause(50);
    EXPECT_EQ(view->horizontalScrollBar()->maximum(), 0);
}

TEST_F(Window, InvalidGoalsCannotBeStarted) {
    open("/warehouse/system.yaml", delivery);
    window.composer()->addGoal({"courier", GoalType::Final, "nowhere"});
    EXPECT_FALSE(window.composer()->valid());
    window.startMission();
    EXPECT_FALSE(window.backend()->missionActive());
    if (dss::ltlAvailable()) window.composer()->addGoal({"courier", GoalType::Ltl, "G F"});
    pause(600);
    shot(window, "invalid");
    EXPECT_FALSE(window.composer()->valid());
}

TEST_F(Window, CancelsAndCloses) {
    open("/warehouse/system.yaml", delivery);
    window.startMission();
    window.backend()->cancel(); // While planning
    ASSERT_TRUE(waitFor([this] { return !window.backend()->missionActive() && !window.backend()->busy(); }));
    window.startMission();
    ASSERT_TRUE(waitFor([this] { return window.backend()->missionActive() && !window.backend()->busy(); }));
    window.backend()->cancel();
    EXPECT_FALSE(window.backend()->missionActive());
    window.startMission(); // Destroyed while planning
}

int main(int argc, char *argv[]) {
    testing::InitGoogleTest(&argc, argv);
    const QTemporaryDir settings; // The ones of the user are not touched
    QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope, settings.path());
    QApplication app {argc, argv};
    QApplication::setOrganizationName("ros2dss_test");
    QApplication::setApplicationName("planner_gui");
    QApplication::setStyle("Fusion");
    if (qEnvironmentVariableIsSet("GUI_DARK")) {
        QPalette dark;
        for (const auto &[role, color]: {std::pair {QPalette::Window, "#202124"}, {QPalette::Base, "#191919"}, {QPalette::Button, "#2c2d30"}, {QPalette::AlternateBase, "#232426"}}) dark.setColor(role, QColor(color));
        for (const auto role: {QPalette::WindowText, QPalette::Text, QPalette::ButtonText, QPalette::ToolTipText}) dark.setColor(role, QColor("#efefef"));
        dark.setColor(QPalette::PlaceholderText, QColor("#9c9c9c"));
        QApplication::setPalette(dark);
    }
    return RUN_ALL_TESTS();
}
