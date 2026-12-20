#include <filesystem>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <QActionGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QFileInfo>
#include <QInputDialog>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QStatusBar>
#include <QToolBar>
#include <rclcpp/utilities.hpp>
#include "main_window.h"
#include "ros_backend.h"
#include "sandbox_backend.h"

namespace gui {
    MainWindow::MainWindow(const bool live) : m_live(live) {
        setWindowTitle("ros2dss planner");
        setDockNestingEnabled(true);
        m_composer = new Composer;
        auto *mission {new QDockWidget(tr("Mission"))};
        mission->setObjectName("mission");
        mission->setWidget(m_composer);
        addDockWidget(Qt::LeftDockWidgetArea, mission);

        auto *center {new QWidget};
        auto *layout {new QVBoxLayout(center)};
        layout->setContentsMargins(0, 0, 0, 0);
        layout->setSpacing(0);
        m_kpi = new KpiBar;
        m_center = new QSplitter(Qt::Vertical);
        m_plans = new QTabWidget;
        m_plans->setObjectName("plans");
        m_plans->setDocumentMode(true);
        m_nets = new QTabWidget;
        m_nets->setObjectName("nets");
        m_nets->setDocumentMode(true);
        m_center->addWidget(m_plans);
        m_center->addWidget(m_nets);
        m_center->setStretchFactor(0, 3);
        m_center->setStretchFactor(1, 4);
        m_center->setChildrenCollapsible(false);
        layout->addWidget(m_kpi);
        layout->addWidget(m_center, 1);
        setCentralWidget(center);

        m_fleet_host = new QWidget;
        (new QVBoxLayout(m_fleet_host))->setContentsMargins(0, 0, 0, 0);
        auto *fleet {new QDockWidget(tr("Fleet"))};
        fleet->setObjectName("fleet");
        fleet->setWidget(m_fleet_host);
        addDockWidget(Qt::RightDockWidgetArea, fleet);
        m_log = new EventLog;
        auto *log {new QDockWidget(tr("Events"))};
        log->setObjectName("events");
        log->setWidget(m_log);
        addDockWidget(Qt::BottomDockWidgetArea, log);
        setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);
        setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);

        m_status = new QLabel;
        statusBar()->addWidget(m_status);
        createActions();
        resize(1400, 900);
        resizeDocks({mission, fleet}, {310, 330}, Qt::Horizontal);
        resizeDocks({log}, {170}, Qt::Vertical);
        const QSettings settings;
        restoreGeometry(settings.value("window/geometry").toByteArray());
        restoreState(settings.value("window/state").toByteArray());
        connect(m_composer, &Composer::changed, this, &MainWindow::updateActions);
        updateActions();
    }

    MainWindow::~MainWindow() {
        m_backend.reset();
        spotPool().waitForDone();
    }

    void MainWindow::createActions() {
        auto *file {menuBar()->addMenu(tr("&File"))};
        file->addAction(tr("&Open a system..."), QKeySequence::Open, this, [this] {
            const QString name {QFileDialog::getOpenFileName(this, tr("System file"), m_system ? QString::fromStdString(m_system->file) : "", tr("System files (*.yaml *.yml)"))};
            if (!name.isEmpty()) open(name);
        });
        auto *examples {file->addMenu(tr("Examples"))};
        try {
            const std::filesystem::path directory {ament_index_cpp::get_package_share_directory("ros2dss_planner") + "/examples"};
            std::vector<std::filesystem::path> files;
            for (const auto &entry: std::filesystem::recursive_directory_iterator(directory)) {
                if (entry.path().extension() == ".yaml" && entry.path().parent_path().filename() != "missions") files.push_back(entry.path());
            }
            std::sort(files.begin(), files.end());
            for (const auto &path: files) {
                examples->addAction(QString::fromStdString((path.parent_path().filename() / path.filename()).string()), this,
                                    [this, name = QString::fromStdString(path.string())] { open(name); });
            }
        } catch (const std::exception &) {
            examples->setEnabled(false);
        }
        file->addAction(tr("&Reload the system"), QKeySequence::Refresh, this, [this] {
            if (!m_system) return;
            const auto mission {m_composer->mission()};
            if (open(QString::fromStdString(m_system->file))) m_composer->setMission(mission);
        });
        file->addSeparator();
        file->addAction(tr("Load a mission..."), this, [this] {
            const QString name {QFileDialog::getOpenFileName(this, tr("Mission"), "", tr("Missions (*.yaml *.yml)"))};
            if (!name.isEmpty()) loadMission(name);
        });
        auto *missions {file->addMenu(tr("Missions"))}; // The ones next to the system file
        missions->setObjectName("missions");
        connect(missions, &QMenu::aboutToShow, this, [this, missions] {
            missions->clear();
            std::vector<std::filesystem::path> files;
            std::error_code error; // No such directory: no mission
            if (m_system) {
                for (const auto &entry: std::filesystem::directory_iterator(std::filesystem::path(m_system->file).parent_path() / "missions", error)) {
                    if (entry.path().extension() == ".yaml") files.push_back(entry.path());
                }
            }
            std::sort(files.begin(), files.end());
            for (const auto &path: files) {
                missions->addAction(QString::fromStdString(path.stem().string()), this,
                                    [this, name = QString::fromStdString(path.string())] { loadMission(name); });
            }
            if (files.empty()) missions->addAction(tr("No folder \"missions\" next to the system file"))->setEnabled(false);
        });
        m_save = file->addAction(tr("&Save the mission..."), QKeySequence::Save, this, [this] {
            const QString name {QFileDialog::getSaveFileName(this, tr("Mission"), "mission.yaml", tr("Missions (*.yaml *.yml)"))};
            if (name.isEmpty()) return;
            try {
                savePreset(name.toStdString(), m_composer->mission());
            } catch (const std::exception &e) {
                QMessageBox::warning(this, tr("Mission"), e.what());
            }
        });
        file->addSeparator();
        m_export = file->addAction(tr("&Export the schedule (SVG, PDF)..."), QKeySequence(tr("Ctrl+E")), this, &MainWindow::exportSchedule);
        file->addSeparator();
        file->addAction(tr("&Quit"), QKeySequence::Quit, this, &QWidget::close);

        auto *bar {addToolBar(tr("Mission"))};
        bar->setObjectName("bar_mission");
        bar->setToolButtonStyle(Qt::ToolButtonTextOnly);
        m_plan = bar->addAction(tr("Plan"), this, &MainWindow::startPlan);
        m_plan->setToolTip(tr("Computes a plan, without executing it"));
        m_execute = bar->addAction(tr("▶ Execute"), this, &MainWindow::startMission);
        m_cancel = bar->addAction(tr("■ Cancel"), this, [this] { if (m_backend) m_backend->cancel(); });
        bar->addSeparator();
        bar->addAction(tr("Fit"), this, [this] {
            if (auto *gantt {qobject_cast<GanttView *>(m_plans->currentWidget())}) gantt->zoom(0);
            for (auto *net: m_net_views) net->fit();
        })->setToolTip(tr("Whole schedule and nets (Ctrl+wheel: zoom of the schedule, wheel: of the nets)"));
        bar->addAction(m_export);
        bar->addSeparator();
        auto *modes {new QActionGroup(this)};
        m_live_action = bar->addAction(tr("Live (ROS 2)"));
        m_sandbox_action = bar->addAction(tr("Sandbox"));
        m_live_action->setToolTip(tr("The running nodes of the planner"));
        m_sandbox_action->setToolTip(tr("Plans and simulates in this window, without ROS"));
        for (auto *action: {m_live_action, m_sandbox_action}) {
            action->setCheckable(true);
            modes->addAction(action);
        }
        (m_live ? m_live_action : m_sandbox_action)->setChecked(true);
        connect(m_live_action, &QAction::triggered, this, [this] { setLive(true); });
        connect(m_sandbox_action, &QAction::triggered, this, [this] { setLive(false); });

        m_sandbox_bar = addToolBar(tr("Sandbox"));
        m_sandbox_bar->setObjectName("bar_sandbox");
        m_play = m_sandbox_bar->addAction(tr("Pause"), this, [this] { if (m_sandbox) m_sandbox->setPlaying(m_play->text() != tr("Pause")); });
        m_step = m_sandbox_bar->addAction(tr("Step"), this, [this] { if (m_sandbox) m_sandbox->step(); });
        m_step->setToolTip(tr("Until a step starts or ends"));
        m_reset = m_sandbox_bar->addAction(tr("Reset markings"), this, [this] { if (m_sandbox) m_sandbox->resetMarkings(); });
        auto *speed {new QComboBox};
        for (const int s: {1, 2, 5, 20}) speed->addItem(QString("×%1").arg(s), s);
        speed->setToolTip(tr("Speed of the simulation"));
        speed->setObjectName("speed");
        connect(speed, &QComboBox::currentIndexChanged, this, [this, speed] { if (m_sandbox) m_sandbox->setSpeed(speed->currentData().toDouble()); });
        m_sandbox_bar->addWidget(speed);
    }

    // ---- System and backend
    bool MainWindow::open(const QString &file) {
        if (!confirmStop(tr("Open another system?"))) return false;
        std::shared_ptr<System> system;
        std::unique_ptr<Backend> backend;
        try {
            system = std::make_shared<System>(loadSystem(file.toStdString()));
            if (m_live) {
                if (!rclcpp::ok()) rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
                backend = std::make_unique<RosBackend>(system, nullptr);
            } else backend = std::make_unique<SandboxBackend>(loadSystem(file.toStdString()), nullptr);
        } catch (const std::exception &e) {
            QMessageBox::warning(this, tr("System"), e.what());
            return false;
        }
        m_backend.reset();
        m_backend = std::move(backend);
        m_sandbox = qobject_cast<SandboxBackend *>(m_backend.get());
        const bool same {m_system && m_system->file == system->file};
        const auto mission {m_composer->mission()};
        m_composer->setSystem(system);

        // Views made for the previous robots
        while (m_plans->count()) delete m_plans->widget(0);
        while (m_nets->count()) delete m_nets->widget(0);
        delete m_fleet_content;
        m_net_views.clear();
        m_system = system;
        m_preview.reset();
        m_planning = m_coordinator = false;
        m_replans = m_laps = 0;
        m_max_replans = system->max_replans;
        m_by_hand.assign(system->robots.size(), {});
        m_kpi->clear();
        m_kpi->set("replans", QString("0 / %1").arg(m_max_replans));

        SyncIndex syncs;
        for (const auto &name: system->syncs()) syncs.emplace(name, syncs.size());
        std::vector<std::string> names;
        for (const auto &robot: system->robots) names.push_back(robot.name);
        m_gantt = new GanttView(names, syncs);
        m_plans->addTab(m_gantt, tr("Schedule"));
        connect(m_gantt, &GanttView::stepClicked, this, &MainWindow::focusStep);
        connect(m_gantt, &GanttView::stepMenu, this, &MainWindow::stepMenu);
        m_fleet_content = new QWidget;
        auto *fleet {new QVBoxLayout(m_fleet_content)};
        fleet->setContentsMargins(0, 0, 0, 0);
        m_fleet = new FleetTable(system, m_live);
        m_map = new MiniMap(system);
        fleet->addWidget(m_fleet, 1);
        fleet->addWidget(m_map, 2);
        m_map->setVisible(m_map->useful());
        m_fleet_host->layout()->addWidget(m_fleet_content);
        for (size_t r {}; r < system->robots.size(); ++r) {
            auto *net {new NetView(system->robots[r], syncs)};
            m_net_views.push_back(net);
            m_nets->addTab(net, QString::fromStdString(names[r]));
            connect(net, &NetView::transitionClicked, this, [this, r](const QString &t) { transitionClicked(r, t); }, Qt::QueuedConnection);
            connect(net, &NetView::transitionMenu, this, [this, r](const QString &t, const QPoint p) { transitionMenu(r, t, p); }, Qt::QueuedConnection);
            connect(net, &NetView::placeMenu, this, [this, r](const size_t p, const QPoint at) { placeMenu(r, p, at); }, Qt::QueuedConnection);
        }
        connectBackend();
        if (same && !mission.goals.empty()) m_composer->setMission(mission);
        else m_composer->addGoal({names.front(), GoalType::Final, ""});
        m_sandbox_bar->setVisible(m_sandbox);
        m_play->setText(tr("Pause"));
        if (m_sandbox) m_sandbox->setSpeed(m_sandbox_bar->findChild<QComboBox *>("speed")->currentData().toDouble());
        QSettings().setValue("system", QString::fromStdString(system->file));
        setWindowTitle(QString("%1 – ros2dss planner").arg(QFileInfo(QString::fromStdString(system->file)).dir().dirName() + "/" + QFileInfo(QString::fromStdString(system->file)).fileName()));
        m_backend->start();
        updateActions();
        return true;
    }

    void MainWindow::setLive(const bool live) {
        if (live == m_live) return;
        m_live = live;
        if (m_system && !open(QString::fromStdString(m_system->file))) {
            m_live = !live;
            (m_live ? m_live_action : m_sandbox_action)->setChecked(true);
        }
    }

    void MainWindow::connectBackend() {
        auto *backend {m_backend.get()};
        connect(backend, &Backend::logged, m_log, &EventLog::add);
        connect(backend, &Backend::stateChanged, this, [this] {
            updateActions();
            updateEnabled();
        });
        connect(backend, &Backend::coordinatorChanged, this, [this](const bool available) {
            m_coordinator = available;
            updateActions();
        });
        connect(backend, &Backend::planningChanged, this, [this](const bool planning) {
            m_planning = planning;
            updateActions();
        });
        connect(backend, &Backend::maxReplans, this, [this](const uint count) {
            m_max_replans = count;
            m_kpi->set("replans", QString("%1 / %2").arg(m_replans).arg(count));
        });
        connect(backend, &Backend::planDetails, this, [this](const qulonglong explored, const std::optional<bool> optimal) {
            m_kpi->set("explored", QString::number(explored));
            if (optimal) m_kpi->setOptimal(optimal, m_gantt->execution().plan.loops());
        });
        connect(backend, &Backend::planned, this, [this](const PlanInfo &info) {
            if (!info.success) {
                m_log->add(LogKind::Failed, "", tr("no plan: %1").arg(QString::fromStdString(info.message)));
                statusBar()->showMessage(tr("No plan: %1").arg(QString::fromStdString(info.message)), 10000);
                return;
            }
            m_preview = info;
            closePreviousPlans();
            m_gantt->setPlan(info.plan);
            m_kpi->clear();
            showPlan(info.plan, info.optimal);
            m_kpi->set("explored", QString::number(info.explored));
            m_kpi->set("time", tr("%1 ms").arg(1000 * info.seconds, 0, 'f', info.seconds < 0.01 ? 1 : 0), tr("Includes the minimisation of the durations"));
            m_log->add(LogKind::Info, "", tr("plan of %1 steps").arg(info.plan.steps.size()));
            if (info.plan.steps.empty()) statusBar()->showMessage(tr("The goals are already fulfilled: nothing to do"), 10000);
        });
        connect(backend, &Backend::missionStarted, this, [this](const bool own, const uint laps) {
            m_laps = laps;
            m_replans = 0;
            closePreviousPlans();
            m_kpi->set("replans", QString("0 / %1").arg(m_max_replans));
            m_kpi->set("lap", "–");
            m_kpi->set("time", "–");
            m_log->add(LogKind::Info, "", own ? tr("mission accepted") : tr("mission started by another client"));
        });
        connect(backend, &Backend::missionEnded, this, [this](const bool success, const QString &message) {
            const QString text {success ? tr("mission completed") : message == tr("cancelled") ? tr("mission cancelled") : tr("mission failed: %1").arg(message)};
            m_log->add(success ? LogKind::Completed : message == tr("cancelled") ? LogKind::Info : LogKind::Failed, "", text);
            statusBar()->showMessage(text, 15000);
            updateActive();
        });
        connect(backend, &Backend::executionChanged, this, [this](const Execution &execution, const bool new_plan, const Execution &previous, const QString &reason) {
            if (new_plan && !previous.plan.steps.empty() && execution.replans > 0) { // The plan replaced is kept in a tab
                auto *view {m_gantt->emptyCopy()};
                view->setExecution(previous);
                const QString title {tr("Plan %1: %2").arg(++m_plan_count).arg(reason.section(':', 0, 0))};
                m_plans->insertTab(1, view, title);
                m_plans->setTabToolTip(1, reason);
                while (m_plans->count() > 11) delete m_plans->widget(m_plans->count() - 1);
            }
            m_gantt->setExecution(execution);
            if (new_plan) {
                // The feedback does not tell whether the plan is minimal: known if it is the one that has been previewed
                const bool previewed {m_preview && m_preview->plan == execution.plan};
                showPlan(execution.plan, previewed ? std::optional(m_preview->optimal) : std::nullopt);
            }
            m_replans = execution.replans;
            m_kpi->set("replans", QString("%1 / %2").arg(execution.replans).arg(m_max_replans), tr("Since the beginning of the mission. The limit is on the replannings since the last lap completed"));
            if (execution.plan.loops()) m_kpi->set("lap", m_laps ? QString("%1 / %2").arg(execution.laps).arg(m_laps) : QString("%1 / ∞").arg(execution.laps));
            updateActive();
        });
        connect(backend, &Backend::progressed, this, [this](const size_t r, const double p) { m_gantt->setProgress(m_system->robots[r].name, p); });
        connect(backend, &Backend::transitionActive, this, [this](const size_t r, const QString &t, const bool active) {
            if (active) m_by_hand[r].insert(t.toStdString());
            else m_by_hand[r].erase(t.toStdString());
            updateActive();
        });
        connect(backend, &Backend::transitionFired, this, [this](const std::vector<size_t> &robots, const QString &t) {
            for (const auto r: robots) m_net_views[r]->animate(t.toStdString());
        });
        connect(backend, &Backend::markingChanged, this, [this](const size_t r, const QVector<uint> &tokens) {
            m_net_views[r]->setMarking(tokens);
            m_fleet->setMarking(r, tokens);
            updateEnabled();
        });
        connect(backend, &Backend::healthChanged, this, [this](const size_t r, const Health &health) { m_fleet->setHealth(r, health); });
        connect(backend, &Backend::moved, this, [this](const size_t r, const Pose &pose, const bool known) { m_map->setPose(r, pose, known); });
        if (m_sandbox) connect(m_sandbox, &SandboxBackend::playingChanged, this, [this](const bool playing) { m_play->setText(playing ? tr("Pause") : tr("Play")); });
    }

    bool MainWindow::confirmStop(const QString &question) {
        if (!m_backend || !m_backend->missionActive()) return true;
        if (!m_backend->live()) return true; // Only a simulation
        QMessageBox box {QMessageBox::Question, question, tr("A mission is being executed."), QMessageBox::NoButton, this};
        box.setInformativeText(tr("Without this window, the robots go on with it."));
        const QAbstractButton *cancel {box.addButton(tr("Cancel the mission"), QMessageBox::DestructiveRole)};
        const QAbstractButton *leave {box.addButton(tr("Let it go on"), QMessageBox::AcceptRole)};
        box.addButton(tr("Stay here"), QMessageBox::RejectRole);
        box.exec();
        if (box.clickedButton() == leave) return true;
        if (box.clickedButton() != cancel) return false;
        m_backend->cancel();
        // Until the robots have stopped
        QEventLoop loop;
        connect(m_backend.get(), &Backend::missionEnded, &loop, &QEventLoop::quit);
        QTimer::singleShot(20000, &loop, &QEventLoop::quit);
        if (m_backend->missionActive()) loop.exec();
        if (!m_backend->missionActive()) return true;
        QMessageBox::warning(this, question, tr("The mission is not stopped: the coordinator has not confirmed the cancellation."));
        return false;
    }

    void MainWindow::closeEvent(QCloseEvent *event) {
        if (!confirmStop(tr("Quit?"))) {
            event->ignore();
            return;
        }
        QSettings settings;
        settings.setValue("window/geometry", saveGeometry());
        settings.setValue("window/state", saveState());
        event->accept();
    }

    void MainWindow::changeEvent(QEvent *event) {
        QMainWindow::changeEvent(event);
        if (event->type() != QEvent::PaletteChange) return;
        for (int i {}; i < m_plans->count(); ++i) if (auto *view {qobject_cast<GanttView *>(m_plans->widget(i))}) view->refresh();
        for (auto *net: m_net_views) net->refresh();
    }

    // ---- Missions
    void MainWindow::startPlan() {
        if (m_backend && m_composer->valid()) m_backend->plan(m_composer->mission());
    }

    void MainWindow::startMission() {
        if (m_backend && m_composer->valid()) m_backend->execute(m_composer->mission());
    }

    void MainWindow::loadMission(const QString &file) {
        try {
            const auto mission {loadPreset(file.toStdString())};
            for (const auto &goal: mission.goals) {
                if (!m_system || m_system->index(goal.robot) < 0) throw std::runtime_error("unknown robot '" + goal.robot + "': open its system first");
            }
            m_composer->setMission(mission);
        } catch (const std::exception &e) {
            QMessageBox::warning(this, tr("Mission"), e.what());
        }
    }

    void MainWindow::showPlan(const PlanData &plan, const std::optional<bool> optimal) {
        m_kpi->set("makespan", tr("%1 s").arg(plan.makespan, 0, 'f', 1), plan.loops() ? tr("End of the first lap") : "");
        m_kpi->set("period", plan.loops() ? tr("%1 s").arg(plan.period, 0, 'f', 1) : "–");
        m_kpi->setOptimal(optimal, plan.loops());
        updateActions();
    }

    void MainWindow::closePreviousPlans() {
        while (m_plans->count() > 1) delete m_plans->widget(1);
        m_plan_count = 0;
    }

    void MainWindow::exportSchedule() {
        auto *view {qobject_cast<GanttView *>(m_plans->currentWidget())};
        if (!view) return;
        QString chosen;
        QString name {QFileDialog::getSaveFileName(this, tr("Export the schedule"), "schedule.pdf", tr("PDF (*.pdf);;SVG (*.svg)"), &chosen)};
        if (name.isEmpty()) return;
        if (const auto suffix {QFileInfo(name).suffix().toLower()}; suffix != "svg" && suffix != "pdf") name += chosen.startsWith("SVG") ? ".svg" : ".pdf";
        try {
            view->exportTo(name);
            statusBar()->showMessage(tr("%1 written").arg(name), 10000);
        } catch (const std::exception &e) {
            QMessageBox::warning(this, tr("Export"), e.what());
        }
    }

    // ---- State
    void MainWindow::updateActions() {
        const bool active {m_backend && m_backend->missionActive()}, busy {m_backend && m_backend->busy()};
        const bool possible {m_backend && m_coordinator && !active && !busy && m_composer->valid()};
        m_plan->setEnabled(possible);
        m_execute->setEnabled(possible);
        m_cancel->setEnabled(active || busy);
        m_save->setEnabled(m_system != nullptr);
        m_export->setEnabled(m_gantt && !m_gantt->execution().plan.steps.empty());
        m_step->setEnabled(m_sandbox && active && !m_planning);
        m_reset->setEnabled(m_sandbox && !active && !busy);
        QString text;
        if (!m_system) text = tr("Open a system file, or an example (File menu)");
        else if (m_planning) text = tr("Planning...");
        else if (active) text = tr("Mission in progress");
        else if (!m_coordinator) text = tr("Waiting for the coordinator: start planner.launch.py with this system file, or use the sandbox");
        else if (busy) text = tr("Transition performed by hand");
        else text = m_live ? tr("Connected") : tr("Sandbox: click on a green transition to fire it, right-click on a place to change its tokens");
        m_status->setText(text);
    }

    void MainWindow::updateEnabled() {
        const bool idle {m_backend && !m_backend->missionActive() && !m_backend->busy()};
        for (size_t r {}; r < m_net_views.size(); ++r) {
            std::set<std::string> ready, waiting;
            for (const auto &t: m_system->robots[r].module.transitions()) {
                if (!m_net_views[r]->enabled(t.name)) continue;
                const auto robots {m_system->participants(r, t.name)};
                const bool all {std::all_of(robots.begin(), robots.end(), [&](const size_t other) { return m_net_views[other]->enabled(t.name); })};
                (all ? ready : waiting).insert(t.name);
            }
            m_net_views[r]->setEnabled(ready, waiting);
            m_net_views[r]->setToolTip(idle ? "" : tr("The marking can only be changed when nothing is being executed"));
        }
    }

    void MainWindow::updateActive() {
        auto active {m_by_hand};
        const auto &execution {m_gantt->execution()};
        for (size_t i {}; i < execution.states.size(); ++i) {
            if (execution.states[i] != StepState::Running) continue;
            for (const auto &name: execution.plan.steps[i].robots) {
                if (const int r {m_system->index(name)}; r >= 0) active[static_cast<size_t>(r)].insert(execution.plan.steps[i].transition);
            }
        }
        for (size_t r {}; r < m_net_views.size(); ++r) {
            m_net_views[r]->setActive(active[r]);
            const Pose *target {nullptr};
            if (const auto &navigation {m_system->robots[r].navigation}) for (const auto &t: active[r]) if (const auto *pose {navigation->target(t)}) target = pose;
            m_map->setTarget(r, target);
        }
    }

    void MainWindow::focusStep(const size_t step) {
        const auto &steps {m_gantt->execution().plan.steps};
        if (step >= steps.size()) return;
        for (auto *net: m_net_views) net->highlight("");
        const auto &robots {steps[step].robots};
        bool shown {false};
        for (const auto &name: robots) {
            const int r {m_system->index(name)};
            if (r < 0) continue;
            m_net_views[static_cast<size_t>(r)]->highlight(steps[step].transition);
            shown = shown || m_nets->currentIndex() == r;
        }
        if (!shown && !robots.empty()) m_nets->setCurrentIndex(m_system->index(robots.front()));
    }

    void MainWindow::stepMenu(const size_t step, const QPoint position) {
        const auto &execution {m_gantt->execution()};
        if (!m_sandbox || !m_backend->missionActive() || step >= execution.states.size()) return;
        const auto state {execution.states[step]};
        if (state != StepState::Running && state != StepState::Pending && !execution.plan.steps[step].loop) return;
        QMenu menu;
        menu.addAction(state == StepState::Running ? tr("Make it fail now") : tr("Make it fail when it starts"), this, [this, step] { m_sandbox->fail(step); });
        menu.exec(position);
    }

    // ---- By hand
    void MainWindow::transitionClicked(const size_t robot, const QString &transition) {
        if (!m_backend || m_backend->missionActive() || m_backend->busy() || !m_net_views[robot]->enabled(transition.toStdString())) return;
        if (m_live) return performDialog(robot, transition, false);
        const auto robots {m_system->participants(robot, transition.toStdString())};
        for (const auto r: robots) {
            if (m_net_views[r]->enabled(transition.toStdString())) continue;
            statusBar()->showMessage(tr("%1 also needs %2, which is not ready").arg(transition, QString::fromStdString(m_system->robots[r].name)), 8000);
            return;
        }
        m_backend->perform(robots, transition.toStdString(), false, true);
    }

    void MainWindow::transitionMenu(const size_t robot, const QString &transition, const QPoint position) {
        if (!m_backend || m_backend->missionActive() || m_backend->busy()) return;
        QMenu menu;
        auto *perform {menu.addAction(m_live ? tr("Perform %1...").arg(transition) : tr("Fire %1").arg(transition), this, [this, robot, transition] { transitionClicked(robot, transition); })};
        perform->setEnabled(m_net_views[robot]->enabled(transition.toStdString()));
        if (m_live && m_system->robots[robot].actions.contains(transition.toStdString())) {
            menu.addAction(tr("Recover from %1...").arg(transition), this, [this, robot, transition] { performDialog(robot, transition, true); })
                ->setToolTip(tr("Brings the robot back to where it was before this transition, if it has been interrupted"));
        }
        menu.exec(position);
    }

    void MainWindow::performDialog(const size_t robot, const QString &transition, const bool recover) {
        const auto robots {m_system->participants(robot, transition.toStdString())};
        const QString name {QString::fromStdString(m_system->robots[robot].name)};
        QDialog dialog {this};
        dialog.setWindowTitle(recover ? tr("Recover") : tr("Perform"));
        auto *layout {new QVBoxLayout(&dialog)};
        layout->addWidget(new QLabel(recover ? tr("Bring <b>%1</b> back to where it was before <b>%2</b>?").arg(name, transition)
                                             : tr("Make <b>%1</b> perform <b>%2</b> now?").arg(name, transition)));
        auto *warning {new QLabel(tr("The robot may move."))};
        layout->addWidget(warning);
        QCheckBox *all {nullptr}, *fire {nullptr};
        if (!recover) {
            if (robots.size() > 1) {
                QStringList others;
                bool ready {true};
                for (const auto r: robots) {
                    if (r != robot) others << QString::fromStdString(m_system->robots[r].name);
                    ready = ready && m_net_views[r]->enabled(transition.toStdString());
                }
                all = new QCheckBox(tr("Together with %1 (synchronisation)").arg(others.join(", ")));
                all->setChecked(ready);
                all->setEnabled(ready);
                if (!ready) all->setToolTip(tr("They are not all ready"));
                layout->addWidget(all);
            }
            fire = new QCheckBox(tr("Then update the marking"));
            fire->setChecked(!all || all->isChecked());
            fire->setEnabled(!all || all->isChecked());
            layout->addWidget(fire);
            if (all) connect(all, &QCheckBox::toggled, fire, [fire](const bool on) { // The marking of one robot alone would be wrong
                fire->setChecked(on);
                fire->setEnabled(on);
            });
        }
        auto *buttons {new QDialogButtonBox(QDialogButtonBox::Cancel)};
        buttons->addButton(recover ? tr("Recover") : tr("Perform"), QDialogButtonBox::AcceptRole);
        connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
        layout->addWidget(buttons);
        if (dialog.exec() != QDialog::Accepted || m_backend->missionActive() || m_backend->busy()) return;
        m_backend->perform(all && all->isChecked() ? robots : std::vector {robot}, transition.toStdString(), recover, fire && fire->isChecked());
    }

    void MainWindow::placeMenu(const size_t robot, const size_t place, const QPoint position) {
        if (!m_backend || m_backend->missionActive() || m_backend->busy()) return;
        const QString name {QString::fromStdString(m_system->robots[robot].module.places()[place])};
        QMenu menu;
        menu.addAction(tr("Tokens of %1...").arg(name), this, [this, robot, place, name] {
            bool accepted {false};
            const int tokens {QInputDialog::getInt(this, tr("Marking"), tr("%1, tokens of %2:").arg(QString::fromStdString(m_system->robots[robot].name), name),
                                                   static_cast<int>(m_net_views[robot]->marking().value(static_cast<int>(place))), 0, 255, 1, &accepted)};
            if (accepted && !m_backend->missionActive()) m_backend->setMarking(robot, place, static_cast<uint32_t>(tokens));
        });
        menu.exec(position);
    }
}
