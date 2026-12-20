#include <cmath>
#include <QCoreApplication>
#include <QPointer>
#include "sandbox_backend.h"

namespace gui {
    QThreadPool &spotPool() {
        static QThreadPool pool;
        pool.setMaxThreadCount(1);
        return pool;
    }

    SandboxBackend::SandboxBackend(System system, QObject *parent) : Backend(parent), m_system(std::make_shared<System>(std::move(system))) {
        for (const auto &robot: m_system->robots) {
            m_initial.push_back(robot.module.marking());
            // As fake_navigation: at the first of its poses
            m_poses.push_back(robot.navigation && !robot.navigation->poses.empty() ? std::optional(robot.navigation->poses.front().second) : std::nullopt);
        }
        m_timer.setInterval(40);
        connect(&m_timer, &QTimer::timeout, this, &SandboxBackend::tick);
    }

    SandboxBackend::~SandboxBackend() {
        if (m_cancelled) *m_cancelled = true; // The task has its own reference to the modules
    }

    void SandboxBackend::start() {
        emit coordinatorChanged(true);
        emit maxReplans(m_system->max_replans);
        for (size_t r {}; r < m_system->robots.size(); ++r) {
            emit healthChanged(r, {true, true, {}});
            publishMarking(r);
        }
        movePoses();
    }

    void SandboxBackend::publishMarking(const size_t robot) {
        const auto &module {m_system->robots[robot].module};
        QVector<uint> tokens;
        for (size_t p {}; p < module.places().size(); ++p) tokens << module.marking().getTokens(p);
        emit markingChanged(robot, tokens);
    }

    // ---- Planning
    void SandboxBackend::compute(const bool resume, const double optimization, std::function<void(const Planned &)> done) {
        m_planning = true;
        emit planningChanged(true);
        emit stateChanged();
        m_cancelled = std::make_shared<std::atomic<bool>>(false);
        std::vector<std::vector<std::string>> forbidden(m_system->robots.size());
        for (const auto &[r, t]: m_forbidden) forbidden[r].push_back(t);
        spotPool().start([self = QPointer<SandboxBackend>(this), system = m_system, goals = m_goals, cancelled = m_cancelled, forbidden,
                          resume, optimization, done = std::move(done)] {
            Planned planned;
            QElapsedTimer clock;
            clock.start();
            try {
                std::vector<dss::RobotModule *> modules;
                std::vector<std::string> names;
                for (auto &robot: system->robots) {
                    modules.push_back(&robot.module);
                    names.push_back(robot.name);
                }
                dss::Plan plan;
                const auto result {dss::planMission(modules, goals, plan, optimization, &planned.info.optimal, forbidden, resume,
                                                    [cancelled] { return cancelled->load(); })};
                planned.status = result.status;
                planned.info.success = result.status == dss::SearchResult::Status::found;
                planned.info.message = result.message;
                planned.info.explored = result.explored;
                planned.info.plan = toPlanData(plan, names);
            } catch (const std::exception &e) {
                planned.status = dss::SearchResult::Status::limit;
                planned.info.success = false;
                planned.info.message = e.what();
            }
            planned.info.seconds = static_cast<double>(clock.nsecsElapsed()) / 1e9;
            // Destroyed in the thread of the interface, which waits for this pool before it ends
            QMetaObject::invokeMethod(qApp, [self, cancelled, planned, done] {
                if (!self) return;
                self->m_planning = false;
                emit self->planningChanged(false);
                if (*cancelled) {
                    if (self->m_active) self->end(false, tr("cancelled"));
                    else emit self->planned({false, "cancelled", {}, false, 0, 0});
                } else done(planned);
                if (self) emit self->stateChanged();
            }, Qt::QueuedConnection);
        });
    }

    void SandboxBackend::setGoals(const Mission &mission) {
        m_goals.assign(m_system->robots.size(), {});
        std::vector<std::vector<dss::Goal>> given(m_system->robots.size());
        for (const auto &row: mission.goals) if (const int r {m_system->index(row.robot)}; r >= 0) given[static_cast<size_t>(r)].push_back(toGoal(row));
        for (size_t r {}; r < given.size(); ++r) m_goals[r] = dss::combineGoals(given[r]);
        m_forbidden.clear();
    }

    void SandboxBackend::plan(const Mission &mission) {
        if (m_planning || m_active) return;
        setGoals(mission);
        compute(false, m_system->optimization_time, [this](const Planned &planned) { emit this->planned(planned.info); });
    }

    // ---- Execution
    void SandboxBackend::execute(const Mission &mission) {
        if (m_planning || m_active) return;
        setGoals(mission);
        m_runner.reset();
        m_lap_count = mission.laps;
        m_laps = m_replans = m_consecutive_replans = 0;
        m_active = true;
        emit missionStarted(true, mission.laps);
        replan(false);
    }

    void SandboxBackend::replan(const bool resume) {
        compute(resume, resume ? m_system->replan_optimization_time : m_system->optimization_time, [this](const Planned &planned) {
            if (planned.status == dss::SearchResult::Status::unreachable && !m_forbidden.empty()) {
                emit logged(LogKind::Warning, "", tr("no plan avoids the failed transitions, they are tried again"));
                m_forbidden.clear();
                return replan(true);
            }
            if (!planned.info.success) return end(false, QString::fromStdString(planned.info.message));
            Execution previous;
            QString reason;
            if (m_runner) {
                previous = {m_runner->plan(), m_runner->states(), m_laps, m_replans - 1};
                const auto &step {m_runner->plan().steps[*m_runner->failedStep()]};
                reason = tr("%1 failed").arg(QString::fromStdString(step.transition));
            }
            m_runner.emplace(planned.info.plan, m_lap_count ? m_lap_count - m_laps : 0);
            publish(true, previous, reason);
            emit planDetails(planned.info.explored, planned.info.optimal);
            m_clock.start();
            m_timer.start();
            if (planned.info.plan.steps.empty()) finishPlan();
        });
    }

    void SandboxBackend::publish(const bool new_plan, const Execution &previous, const QString &reason) {
        emit executionChanged({m_runner->plan(), m_runner->states(), m_laps + m_runner->laps(), m_replans}, new_plan, previous, reason);
        for (const auto id: m_runner->running()) {
            for (const auto &name: m_runner->plan().steps[id].robots) emit progressed(static_cast<size_t>(m_system->index(name)), m_runner->progress(id));
        }
        movePoses();
    }

    void SandboxBackend::tick() {
        const double elapsed {static_cast<double>(m_clock.restart()) / 1000};
        if (!m_active || m_planning || !m_runner || !m_playing) return;
        handle(m_runner->advance(elapsed * m_speed));
    }

    void SandboxBackend::step() {
        if (!m_active || m_planning || !m_runner) return;
        setPlaying(false);
        auto events {m_runner->advance(0)};
        if (events.empty()) if (const auto wait {m_runner->nextCompletion()}) events = m_runner->advance(*wait);
        handle(events);
    }

    void SandboxBackend::fail(const size_t step) {
        if (!m_active || m_planning || !m_runner) return;
        const auto events {m_runner->fail(step)};
        if (events.empty()) {
            emit logged(LogKind::Info, "", tr("%1 will fail when it starts").arg(QString::fromStdString(m_runner->plan().steps.at(step).transition)));
        }
        handle(events);
    }

    void SandboxBackend::handle(const std::vector<PlanRunner::Event> &events) {
        for (const auto &event: events) {
            if (event.kind == PlanRunner::Event::Kind::Lap) {
                m_consecutive_replans = 0; // As the coordinator
                m_forbidden.clear();
                emit logged(LogKind::Info, "", tr("lap %1 completed").arg(m_laps + event.step));
                continue;
            }
            const auto &step {m_runner->plan().steps[event.step]};
            const QString transition {QString::fromStdString(step.transition)};
            QStringList names;
            std::vector<size_t> robots;
            for (const auto &name: step.robots) {
                names << QString::fromStdString(name);
                robots.push_back(static_cast<size_t>(m_system->index(name)));
            }
            switch (event.kind) {
                case PlanRunner::Event::Kind::Started: emit logged(LogKind::Started, names.join(", "), tr("%1 started").arg(transition)); break;
                case PlanRunner::Event::Kind::Failed:
                    emit logged(LogKind::Failed, names.join(", "), tr("%1 failed (injected)").arg(transition));
                    for (const auto r: robots) m_forbidden.emplace(r, step.transition);
                    break;
                default:
                    emit logged(LogKind::Completed, names.join(", "), tr("%1 completed").arg(transition));
                    for (const auto r: robots) {
                        if (!m_system->robots[r].module.fire(step.transition)) return end(false, tr("%1 is not enabled").arg(transition));
                        if (const auto &nav {m_system->robots[r].navigation}) if (const auto *pose {nav->target(step.transition)}) m_poses[r] = *pose;
                        publishMarking(r);
                    }
                    emit transitionFired(robots, transition);
            }
        }
        publish();
        if (m_runner->finished()) finishPlan();
    }

    void SandboxBackend::finishPlan() {
        m_timer.stop();
        m_laps += m_runner->laps();
        if (!m_runner->failedStep() || (m_lap_count && m_laps >= m_lap_count)) return end(true, "");
        if (m_consecutive_replans >= m_system->max_replans) return end(false, tr("no replanning left"));
        ++m_consecutive_replans;
        ++m_replans;
        replan(true);
    }

    void SandboxBackend::end(const bool success, const QString &message) {
        m_timer.stop();
        m_active = false;
        if (m_runner) {
            m_runner->stop();
            emit executionChanged({m_runner->plan(), m_runner->states(), m_laps, m_replans}, false, {}, "");
        }
        movePoses();
        emit missionEnded(success, message);
        emit stateChanged();
    }

    void SandboxBackend::cancel() {
        if (m_planning) *m_cancelled = true;
        else if (m_active) {
            m_laps += m_runner->laps();
            end(false, tr("cancelled"));
        }
    }

    void SandboxBackend::setPlaying(const bool playing) {
        if (playing == m_playing) return;
        m_playing = playing;
        m_clock.start();
        emit playingChanged(playing);
    }

    void SandboxBackend::movePoses() {
        std::vector<std::optional<Pose>> poses {m_poses};
        if (m_runner) {
            for (const auto id: m_runner->running()) {
                const auto &step {m_runner->plan().steps[id]};
                for (const auto &name: step.robots) {
                    const auto r {static_cast<size_t>(m_system->index(name))};
                    const auto &nav {m_system->robots[r].navigation};
                    const auto *target {nav ? nav->target(step.transition) : nullptr};
                    if (!target || !poses[r]) continue;
                    const double ratio {m_runner->progress(id)}, dx {target->x - poses[r]->x}, dy {target->y - poses[r]->y};
                    poses[r] = Pose {poses[r]->x + ratio * dx, poses[r]->y + ratio * dy, std::hypot(dx, dy) > 0.01 ? std::atan2(dy, dx) : target->yaw};
                }
            }
        }
        for (size_t r {}; r < poses.size(); ++r) if (poses[r]) emit moved(r, *poses[r], true);
    }

    // ---- By hand
    void SandboxBackend::setMarking(const size_t robot, const size_t place, const uint32_t tokens) {
        if (m_active || m_planning) return;
        auto &module {m_system->robots[robot].module};
        auto marking {module.marking()};
        marking.setTokens(place, tokens);
        module.setMarking(marking);
        publishMarking(robot);
        emit logged(LogKind::Info, QString::fromStdString(m_system->robots[robot].name),
                    tr("marking changed: %1 = %2").arg(QString::fromStdString(module.places()[place])).arg(tokens));
    }

    void SandboxBackend::perform(const std::vector<size_t> &robots, const std::string &transition, bool, bool) {
        if (m_active || m_planning) return;
        for (const auto r: robots) if (!m_system->robots[r].module.canFire(transition)) return;
        QStringList names;
        for (const auto r: robots) {
            auto &robot {m_system->robots[r]};
            robot.module.fire(transition);
            names << QString::fromStdString(robot.name);
            if (robot.navigation) if (const auto *pose {robot.navigation->target(transition)}) m_poses[r] = *pose;
            publishMarking(r);
        }
        emit transitionFired(robots, QString::fromStdString(transition));
        emit logged(LogKind::Completed, names.join(", "), tr("%1 fired by hand").arg(QString::fromStdString(transition)));
        m_runner.reset();
        movePoses();
    }

    void SandboxBackend::resetMarkings() {
        if (m_active || m_planning) return;
        m_runner.reset();
        for (size_t r {}; r < m_system->robots.size(); ++r) {
            auto &robot {m_system->robots[r]};
            robot.module.setMarking(m_initial[r]);
            if (robot.navigation && !robot.navigation->poses.empty()) m_poses[r] = robot.navigation->poses.front().second;
            publishMarking(r);
        }
        movePoses();
        emit logged(LogKind::Info, "", tr("initial markings restored"));
    }
}
