#include <cmath>
#include <unistd.h>
#include <QRegularExpression>
#include <tf2/exceptions.h>
#include "ros_backend.h"

using namespace std::chrono_literals;
namespace msgs = ros2dss_planner_msgs;
using Status = action_msgs::msg::GoalStatus;

namespace gui {
    namespace {
        std::vector<msgs::msg::RobotGoal> goalsOf(const Mission &mission) {
            std::vector<msgs::msg::RobotGoal> result;
            for (const auto &row: mission.goals) {
                const auto goal {toGoal(row)};
                auto &msg {result.emplace_back()};
                msg.robot = row.robot;
                msg.type = goal.ltl ? msgs::msg::RobotGoal::LTL : msgs::msg::RobotGoal::FINAL;
                msg.condition = goal.text;
                msg.keep_moving = goal.keep_moving;
            }
            return result;
        }

        PlanData fromMsg(const msgs::msg::Plan &msg) {
            PlanData plan;
            plan.makespan = msg.makespan;
            plan.period = msg.period;
            for (const auto &step: msg.steps) {
                plan.steps.push_back({step.transition, step.robots, step.start, step.duration, step.predecessors, step.loop});
            }
            return plan;
        }

        int64_t steadyNow() { return std::chrono::steady_clock::now().time_since_epoch().count(); }

        QString join(const std::vector<std::string> &names) {
            QStringList list;
            for (const auto &n: names) list << QString::fromStdString(n);
            return list.join(", ");
        }
    }

    RosBackend::RosBackend(std::shared_ptr<const System> system, QObject *parent) : Backend(parent), m_system(std::move(system)) {
        // Several windows may be open, and a window opening another system has two nodes for a moment
        static int count {0};
        m_node = std::make_shared<rclcpp::Node>("planner_gui_" + std::to_string(getpid()) + "_" + std::to_string(++count));
        const auto qos {rclcpp::ServicesQoS()};
        m_get_plan = m_node->create_client<msgs::srv::GetPlan>("/get_plan", qos);
        m_execute = rclcpp_action::create_client<Execute>(m_node, "/execute_mission");
        m_parameters = std::make_shared<rclcpp::AsyncParametersClient>(m_node, "/coordinator");
        m_subscriptions.push_back(m_node->create_subscription<Execute::Impl::FeedbackMessage>(
            "/execute_mission/_action/feedback", 50, [this](const Execute::Impl::FeedbackMessage::ConstSharedPtr msg) {
                later([this, msg] { onFeedback(*msg); });
            }));
        m_subscriptions.push_back(m_node->create_subscription<action_msgs::msg::GoalStatusArray>(
            "/execute_mission/_action/status", rclcpp::QoS(1).transient_local(), [this](const action_msgs::msg::GoalStatusArray::ConstSharedPtr msg) {
                later([this, msg] { onStatus(*msg); });
            }));
        // Volatile: only what is logged from now on
        m_subscriptions.push_back(m_node->create_subscription<rcl_interfaces::msg::Log>("/rosout", rclcpp::QoS(200),
            [this](const rcl_interfaces::msg::Log::ConstSharedPtr msg) { later([this, msg] { onLog(*msg); }); }));
        for (size_t r {}; r < m_system->robots.size(); ++r) {
            const auto &robot {m_system->robots[r]};
            const std::string prefix {"/" + robot.name + "/"};
            auto link {std::make_unique<RobotLink>()};
            link->perform = rclcpp_action::create_client<Perform>(m_node, prefix + "perform");
            link->set_marking = m_node->create_client<msgs::srv::SetMarking>(prefix + "set_marking", qos);
            link->fire = m_node->create_client<msgs::srv::FireTransition>(prefix + "fire_transition", qos);
            link->subscriptions.push_back(m_node->create_subscription<msgs::msg::RobotState>(
                prefix + "state", rclcpp::QoS(1).transient_local(), [this, r](const msgs::msg::RobotState::ConstSharedPtr msg) {
                    const auto &module {m_system->robots[r].module};
                    QVector<uint> tokens(static_cast<int>(module.places().size()), 0);
                    QString unknown;
                    for (size_t i {}; i < std::min(msg->places.size(), msg->tokens.size()); ++i) {
                        if (const int p {module.placeIndex(msg->places[i])}; p >= 0) tokens[p] = msg->tokens[i];
                        else unknown = QString::fromStdString(msg->places[i]);
                    }
                    later([this, r, tokens, unknown] {
                        if (!unknown.isEmpty()) {
                            emit logged(LogKind::Warning, QString::fromStdString(m_system->robots[r].name),
                                        tr("place '%1' is not in the file opened here: is it the one the nodes use?").arg(unknown));
                        }
                        emit markingChanged(r, tokens);
                    });
                }));
            link->subscriptions.push_back(m_node->create_subscription<Perform::Impl::FeedbackMessage>(
                prefix + "perform/_action/feedback", 10, [this, r](const Perform::Impl::FeedbackMessage::ConstSharedPtr msg) {
                    later([this, r, p = static_cast<double>(msg->feedback.progress)] { emit progressed(r, p); });
                }));
            if (robot.navigation) {
                auto *const raw {link.get()};
                const auto receive {[raw](const tf2_msgs::msg::TFMessage &msg, const bool is_static) {
                    for (const auto &t: msg.transforms) {
                        try {
                            raw->tf.setTransform(t, "", is_static);
                        } catch (const tf2::TransformException &) {} // Invalid: ignored, as by tf2_ros
                    }
                    if (!is_static) raw->tf_time = steadyNow();
                }};
                link->subscriptions.push_back(m_node->create_subscription<tf2_msgs::msg::TFMessage>(
                    prefix + "tf", 100, [receive](const tf2_msgs::msg::TFMessage::ConstSharedPtr msg) { receive(*msg, false); }));
                link->subscriptions.push_back(m_node->create_subscription<tf2_msgs::msg::TFMessage>(
                    prefix + "tf_static", rclcpp::QoS(100).transient_local(),
                    [receive](const tf2_msgs::msg::TFMessage::ConstSharedPtr msg) { receive(*msg, true); }));
            }
            m_robots.push_back(std::move(link));
        }
        connect(&m_health_timer, &QTimer::timeout, this, &RosBackend::checkHealth);
        connect(&m_pose_timer, &QTimer::timeout, this, &RosBackend::checkPoses);
    }

    RosBackend::~RosBackend() {
        while (m_spinning) { // Again: it has no effect before spin() has really begun
            m_executor.cancel();
            std::this_thread::sleep_for(2ms);
        }
        if (m_thread.joinable()) m_thread.join();
    }

    void RosBackend::start() {
        m_executor.add_node(m_node);
        m_spinning = true;
        m_thread = std::thread([this] {
            try {
                m_executor.spin();
            } catch (const std::exception &e) {
                later([this, text = QString(e.what())] { emit logged(LogKind::Failed, "", tr("connection to ROS lost: %1").arg(text)); });
            }
            m_spinning = false;
        });
        m_health_timer.start(1000);
        m_pose_timer.start(100);
        emit coordinatorChanged(false);
        for (size_t r {}; r < m_robots.size(); ++r) emit healthChanged(r, {});
    }

    void RosBackend::checkHealth() {
        if (!rclcpp::ok()) return;
        const bool coordinator {m_execute->action_server_is_ready() && m_get_plan->service_is_ready()};
        if (coordinator != m_coordinator) {
            m_coordinator = coordinator;
            emit coordinatorChanged(coordinator);
            emit logged(coordinator ? LogKind::Info : LogKind::Warning, "", coordinator ? tr("coordinator connected") : tr("coordinator lost"));
            if (coordinator) readParameters();
            else {
                if (m_planning) {
                    m_planning = false;
                    ++m_plan_request;
                    emit planningChanged(false);
                    emit planned({false, "the coordinator has stopped", {}, false, 0, 0});
                }
                if (m_mission) end(false, tr("the coordinator has stopped"));
                emit stateChanged();
            }
        }
        for (size_t r {}; r < m_robots.size(); ++r) {
            auto &link {*m_robots[r]};
            Health health;
            health.node = link.set_marking->service_is_ready();
            health.perform = link.perform->action_server_is_ready();
            const auto &robot {m_system->robots[r]};
            QStringList servers;
            for (const auto &[_, action]: robot.actions) servers << QString::fromStdString(action);
            if (robot.navigation) servers << QString::fromStdString(robot.navigation->action);
            servers.removeDuplicates();
            for (const auto &server: servers) {
                const std::string name {server.startsWith('/') ? server.toStdString() : "/" + robot.name + "/" + server.toStdString()};
                if (!m_node->count_publishers(name + "/_action/status")) health.missing << server;
            }
            if (health == link.health) continue;
            link.health = health;
            emit healthChanged(r, health);
        }
    }

    void RosBackend::readParameters() {
        m_parameters->get_parameters({"max_replans", "robots"}, [this](const std::shared_future<std::vector<rclcpp::Parameter>> future) {
            std::vector<rclcpp::Parameter> values;
            try {
                values = future.get();
            } catch (const std::exception &) {
                return;
            }
            later([this, values] {
                for (const auto &p: values) {
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) emit maxReplans(static_cast<uint>(p.as_int()));
                    if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY) continue;
                    std::vector<std::string> own;
                    for (const auto &robot: m_system->robots) own.push_back(robot.name);
                    auto names {p.as_string_array()};
                    std::sort(names.begin(), names.end());
                    std::sort(own.begin(), own.end());
                    if (names != own) {
                        emit logged(LogKind::Warning, "", tr("the coordinator has other robots (%1) than the file opened here").arg(join(p.as_string_array())));
                    }
                }
            });
        });
    }

    void RosBackend::checkPoses() {
        for (size_t r {}; r < m_robots.size(); ++r) {
            auto &link {*m_robots[r]};
            const auto &navigation {m_system->robots[r].navigation};
            const int64_t last {link.tf_time};
            if (!navigation || !last) continue;
            bool known {steadyNow() - last < 3'000'000'000};
            Pose pose;
            if (known) {
                try {
                    const auto t {link.tf.lookupTransform(navigation->frame, navigation->base_frame, tf2::TimePointZero).transform};
                    const auto &q {t.rotation};
                    pose = {t.translation.x, t.translation.y, std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
                } catch (const tf2::TransformException &) {
                    known = false; // Not localised yet
                }
            }
            if (known || link.pose_known) emit moved(r, pose, known);
            link.pose_known = known;
        }
    }

    // ---- Missions
    void RosBackend::plan(const Mission &mission) {
        if (!m_get_plan->service_is_ready()) {
            emit planned({false, "the coordinator is not available", {}, false, 0, 0});
            return;
        }
        auto request {std::make_shared<msgs::srv::GetPlan::Request>()};
        request->goals = goalsOf(mission);
        m_planning = true;
        emit planningChanged(true);
        emit stateChanged();
        m_get_plan->async_send_request(request, [this, id = ++m_plan_request](const rclcpp::Client<msgs::srv::GetPlan>::SharedFuture future) {
            const auto response {future.get()};
            later([this, response, id] {
                if (id != m_plan_request || !m_planning) return; // Given up
                m_planning = false;
                emit planningChanged(false);
                emit planned({response->success, response->message, fromMsg(response->plan), response->optimal, response->explored_states,
                              response->planning_time});
                emit stateChanged();
            });
        });
    }

    void RosBackend::execute(const Mission &mission) {
        if (missionActive()) return;
        if (!m_execute->action_server_is_ready()) {
            emit logged(LogKind::Failed, "", tr("the coordinator is not available"));
            return;
        }
        m_laps = mission.laps;
        m_cancel_request = false;
        send(mission, 1);
        emit stateChanged();
    }

    void RosBackend::send(const Mission &mission, const int attempt) {
        const uint32_t id {m_request = ++m_requests};
        Execute::Goal goal;
        goal.goals = goalsOf(mission);
        goal.laps = mission.laps;
        rclcpp_action::Client<Execute>::SendGoalOptions options;
        options.goal_response_callback = [this, id](const ExecuteHandle::SharedPtr &handle) {
            later([this, handle, id] {
                if (id != m_request) { // Given up
                    if (handle) m_execute->async_cancel_goal(handle);
                    return;
                }
                m_request = 0;
                if (!handle) {
                    emit logged(LogKind::Failed, "", tr("mission refused: another one is being planned or executed"));
                } else {
                    m_own = handle;
                    begin(handle->get_goal_id(), true);
                    if (m_cancel_request) cancel();
                }
                emit stateChanged();
            });
        };
        options.result_callback = [this](const ExecuteHandle::WrappedResult &result) {
            later([this, result] {
                if (!m_mission || *m_mission != result.goal_id) return;
                end(result.code == rclcpp_action::ResultCode::SUCCEEDED, result.code == rclcpp_action::ResultCode::CANCELED ? tr("cancelled")
                    : QString::fromStdString(result.result ? result.result->message : "no result"));
            });
        };
        m_execute->async_send_goal(goal, options);
        // The answer may be lost just after the connection; the mission is then not started
        QTimer::singleShot(5000, this, [this, mission, attempt, id] {
            if (id != m_request) return;
            if (attempt < 3 && !m_cancel_request && m_execute->action_server_is_ready()) {
                send(mission, attempt + 1);
                return;
            }
            m_request = 0;
            emit logged(LogKind::Failed, "", m_cancel_request ? tr("mission cancelled before it was accepted") : tr("the coordinator does not answer"));
            emit stateChanged();
        });
    }

    void RosBackend::cancel() {
        if (m_manual) {
            m_manual->cancelled = true;
            for (size_t i {}; i < m_manual->handles.size(); ++i) {
                if (m_manual->handles[i]) m_robots[m_manual->robots[i]]->perform->async_cancel_goal(m_manual->handles[i]);
            }
        }
        if (m_planning) { // The coordinator cannot be interrupted: its answer will be ignored
            m_planning = false;
            ++m_plan_request;
            emit planningChanged(false);
            emit stateChanged();
            emit logged(LogKind::Info, "", tr("plan no longer expected (the coordinator may still be computing it)"));
        }
        if (m_request) m_cancel_request = true;
        if (!m_mission) return;
        emit logged(LogKind::Info, "", tr("cancelling the mission"));
        try {
            if (m_own) m_execute->async_cancel_goal(m_own);
            else m_execute->async_cancel_all_goals(); // Started by another client
        } catch (const std::exception &e) { // It has just finished
            emit logged(LogKind::Info, "", e.what());
        }
    }

    void RosBackend::begin(const GoalId &id, const bool own) {
        if (m_mission && *m_mission == id) return;
        if (!m_tracked || *m_tracked != id) m_tracker.reset(); // Otherwise, its feedback has come before
        m_mission = m_tracked = id;
        if (!own) m_own.reset();
        emit missionStarted(own, own ? m_laps : 0);
        emit stateChanged();
    }

    void RosBackend::end(const bool success, const QString &message) {
        m_mission.reset();
        m_own.reset();
        m_tracker.end();
        if (m_tracker.started()) emit executionChanged(m_tracker.execution(), false, {}, "");
        emit missionEnded(success, message);
        emit stateChanged();
    }

    void RosBackend::onStatus(const action_msgs::msg::GoalStatusArray &message) {
        for (const auto &goal: message.status_list) {
            const GoalId id {goal.goal_info.goal_id.uuid};
            const bool active {goal.status == Status::STATUS_ACCEPTED || goal.status == Status::STATUS_EXECUTING || goal.status == Status::STATUS_CANCELING};
            if (active) {
                if (!m_mission && !m_request) begin(id, false);
            } else if (m_mission && *m_mission == id && !m_own) { // The result of the other missions is only known by their client
                end(goal.status == Status::STATUS_SUCCEEDED, goal.status == Status::STATUS_CANCELED ? tr("cancelled") : tr("failed"));
            } else if (m_mission && *m_mission == id) { // Its result tells more, unless it has been lost
                QTimer::singleShot(3000, this, [this, id, status = goal.status] {
                    if (m_mission && *m_mission == id) end(status == Status::STATUS_SUCCEEDED, tr("finished, but its result has been lost"));
                });
            }
        }
    }

    void RosBackend::onFeedback(const Execute::Impl::FeedbackMessage &message) {
        const GoalId id {message.goal_id.uuid};
        if (m_request) { // The answer to our request comes by another way: it may be later
            if (!m_tracked || *m_tracked != id) m_tracker.reset();
            m_tracked = id;
        } else if (!m_mission) {
            if (m_tracked && *m_tracked == id) return; // Late feedback of a mission that is over
            begin(id, false);
        } else if (*m_mission != id) return;
        const auto &feedback {message.feedback};
        const auto update {m_tracker.feedback(fromMsg(feedback.plan), feedback.completed, feedback.running, feedback.laps, feedback.event)};
        const auto &event {update.event};
        if (m_tracker.started()) {
            emit executionChanged(m_tracker.execution(), update.new_plan, m_tracker.previous(), QString::fromStdString(update.ended_by));
        }
        const QString robots {join(event.robots)}, transition {QString::fromStdString(event.transition)};
        switch (event.kind) {
            case EventKind::Started: emit logged(LogKind::Started, robots, tr("%1 started").arg(transition)); break;
            case EventKind::Retried: emit logged(LogKind::Recovery, robots, tr("%1 started again (RETRY)").arg(transition)); break;
            case EventKind::Failed: emit logged(LogKind::Failed, robots, tr("%1 failed: %2").arg(transition, QString::fromStdString(event.reason))); break;
            case EventKind::Recovering: emit logged(LogKind::Recovery, robots, tr("going back to where it was before %1 (RECOVER)").arg(transition)); break;
            case EventKind::Completed: {
                emit logged(LogKind::Completed, robots, tr("%1 completed").arg(transition));
                std::vector<size_t> indices;
                for (const auto &name: event.robots) if (const int r {m_system->index(name)}; r >= 0) indices.push_back(static_cast<size_t>(r));
                emit transitionFired(indices, transition);
                break;
            }
            case EventKind::Lap:
            case EventKind::Other: emit logged(LogKind::Info, "", QString::fromStdString(feedback.event)); break;
        }
    }

    void RosBackend::onLog(const rcl_interfaces::msg::Log &message) {
        static const QRegularExpression learned {R"(^(\S+): [\d.]+ s, ([\d.]+) s expected from now on$)"};
        static const QRegularExpression plan {R"(^Plan of \d+ steps.*\((\d+) global states explored\)$)"};
        const QString text {QString::fromStdString(message.msg)};
        const QStringList name {QString::fromStdString(message.name).split('.')};
        const bool warning {message.level >= rcl_interfaces::msg::Log::WARN};
        if (name.first() == "coordinator") {
            if (const auto match {plan.match(text)}; match.hasMatch()) emit planDetails(match.captured(1).toULongLong(), std::nullopt);
            else if (warning) emit logged(LogKind::Warning, "", text);
            return;
        }
        const int robot {m_system->index(name.first().toStdString())};
        if (robot < 0 || name.size() != 2) return;
        if (name[1] == "robot") {
            if (const auto match {learned.match(text)}; match.hasMatch()) {
                emit durationLearned(static_cast<size_t>(robot), match.captured(1), match.captured(2).toDouble());
                emit logged(LogKind::Learned, name.first(), text);
            } else if (warning) emit logged(LogKind::Warning, name.first(), text);
        } else if (name[1] == "nav2_performer") {
            emit logged(warning ? LogKind::Warning : LogKind::Info, name.first(), text);
        }
    }

    // ---- By hand
    void RosBackend::setMarking(const size_t robot, const size_t place, const uint32_t tokens) {
        const QString name {QString::fromStdString(m_system->robots[robot].name)}, p {QString::fromStdString(m_system->robots[robot].module.places()[place])};
        if (!m_robots[robot]->set_marking->service_is_ready()) {
            emit logged(LogKind::Failed, name, tr("the robot is not available"));
            return;
        }
        auto request {std::make_shared<msgs::srv::SetMarking::Request>()};
        request->places = {p.toStdString()};
        request->tokens = {tokens};
        m_robots[robot]->set_marking->async_send_request(request, [this, name, p, tokens](const rclcpp::Client<msgs::srv::SetMarking>::SharedFuture future) {
            const auto response {future.get()};
            later([this, response, name, p, tokens] {
                if (response->success) emit logged(LogKind::Info, name, tr("marking corrected: %1 = %2").arg(p).arg(tokens));
                else emit logged(LogKind::Failed, name, tr("marking not changed: %1").arg(QString::fromStdString(response->message)));
            });
        });
    }

    void RosBackend::perform(const std::vector<size_t> &robots, const std::string &transition, const bool recover, const bool fire) {
        if (m_manual || missionActive()) return;
        const QString t {QString::fromStdString(transition)};
        for (const auto r: robots) {
            if (m_robots[r]->perform->action_server_is_ready()) continue;
            emit logged(LogKind::Failed, QString::fromStdString(m_system->robots[r].name), tr("the robot is not available"));
            return;
        }
        auto manual {std::make_shared<Manual>()};
        manual->transition = transition;
        manual->robots = robots;
        manual->handles.resize(robots.size());
        manual->remaining = robots.size();
        manual->fire = fire && !recover;
        m_manual = manual;
        for (size_t i {}; i < robots.size(); ++i) {
            const size_t r {robots[i]};
            const QString name {QString::fromStdString(m_system->robots[r].name)};
            Perform::Goal goal;
            goal.robot = m_system->robots[r].name;
            goal.transition = transition;
            goal.mode = recover ? Perform::Goal::RECOVER : Perform::Goal::PERFORM;
            rclcpp_action::Client<Perform>::SendGoalOptions options;
            const auto finished {[this, manual, r, name, t, recover](const bool success, const QString &message) {
                emit transitionActive(r, t, false);
                emit logged(success ? LogKind::Completed : LogKind::Failed, name, success ? (recover ? tr("%1: back to where it was").arg(t) : tr("%1 performed").arg(t))
                            : tr("%1 failed: %2").arg(t, message));
                manual->success = manual->success && success;
                if (!--manual->remaining && m_manual == manual) finishManual();
            }};
            options.goal_response_callback = [this, manual, i, r, finished](const PerformHandle::SharedPtr &handle) {
                later([this, manual, i, r, finished, handle] {
                    if (!handle) return finished(false, tr("refused by the robot (see its log)"));
                    manual->handles[i] = handle;
                    if (manual->cancelled) m_robots[r]->perform->async_cancel_goal(handle);
                });
            };
            options.result_callback = [this, finished](const PerformHandle::WrappedResult &result) {
                const bool success {result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success};
                later([finished, success, message = QString::fromStdString(result.result ? result.result->message : "no result")] { finished(success, message); });
            };
            emit transitionActive(r, t, true);
            emit logged(recover ? LogKind::Recovery : LogKind::Started, name, recover ? tr("%1: RECOVER, by hand").arg(t) : tr("%1 started by hand").arg(t));
            m_robots[r]->perform->async_send_goal(goal, options);
        }
        // Without any answer, the goal may have been lost: the interface must not stay blocked
        QTimer::singleShot(10000, this, [this, manual] {
            if (m_manual != manual || std::any_of(manual->handles.begin(), manual->handles.end(), [](const auto &h) { return h != nullptr; })) return;
            for (const auto r: manual->robots) emit transitionActive(r, QString::fromStdString(manual->transition), false);
            emit logged(LogKind::Failed, "", tr("%1: no answer").arg(QString::fromStdString(manual->transition)));
            m_manual.reset();
            emit stateChanged();
        });
        emit stateChanged();
    }

    void RosBackend::finishManual() {
        const auto manual {m_manual};
        m_manual.reset();
        emit stateChanged();
        if (!manual->success || !manual->fire) return;
        for (const auto r: manual->robots) {
            auto request {std::make_shared<msgs::srv::FireTransition::Request>()};
            request->transition = manual->transition;
            m_robots[r]->fire->async_send_request(request, [this, r](const rclcpp::Client<msgs::srv::FireTransition>::SharedFuture future) {
                const auto response {future.get()};
                later([this, r, response] {
                    if (response->success) return;
                    emit logged(LogKind::Failed, QString::fromStdString(m_system->robots[r].name),
                                tr("marking not updated: %1").arg(QString::fromStdString(response->message)));
                });
            });
        }
        emit transitionFired(manual->robots, QString::fromStdString(manual->transition));
    }
}
