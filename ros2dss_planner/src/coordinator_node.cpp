/*
 * Plans the missions (service get_plan) and executes them (action execute_mission). It knows nothing of the nets of the
 * robots: it only combines the local states they expand, then dispatches the steps of the plan as soon as their
 * predecessors are completed, repeating the loop of the plan if it has one. When a step fails, it replans from the current
 * markings of the robots.
 */
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <map>
#include <mutex>
#include <optional>
#include <queue>
#include <set>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros2dss_planner_msgs/action/execute_mission.hpp>
#include <ros2dss_planner_msgs/action/perform_transition.hpp>
#include <ros2dss_planner_msgs/srv/compute_local_plan.hpp>
#include <ros2dss_planner_msgs/srv/compute_timed_plan.hpp>
#include <ros2dss_planner_msgs/srv/expand_entries.hpp>
#include <ros2dss_planner_msgs/srv/expand_states.hpp>
#include <ros2dss_planner_msgs/srv/fire_transition.hpp>
#include <ros2dss_planner_msgs/srv/get_plan.hpp>
#include <ros2dss_planner_msgs/srv/prepare_search.hpp>
#include "Planner.h"

using namespace std::chrono_literals;
namespace msgs = ros2dss_planner_msgs;
using Execute = msgs::action::ExecuteMission;
using Perform = msgs::action::PerformTransition;
using ExecuteHandle = rclcpp_action::ServerGoalHandle<Execute>;
using PerformHandle = rclcpp_action::ClientGoalHandle<Perform>;

class Coordinator : public rclcpp::Node {
    struct Robot {
        std::string name;
        rclcpp::Client<msgs::srv::PrepareSearch>::SharedPtr prepare;
        rclcpp::Client<msgs::srv::ExpandStates>::SharedPtr expand;
        rclcpp::Client<msgs::srv::ComputeLocalPlan>::SharedPtr local_plan;
        rclcpp::Client<msgs::srv::ExpandEntries>::SharedPtr expand_entries;
        rclcpp::Client<msgs::srv::ComputeTimedPlan>::SharedPtr timed_plan;
        rclcpp::Client<msgs::srv::FireTransition>::SharedPtr fire;
        rclcpp_action::Client<Perform>::SharedPtr perform;
    };

    // Transitions not to be used by a robot: the same name may be a local transition of another one
    using Forbidden = std::set<std::pair<size_t, std::string>>;

    // Robot to bring back to where it was before an interrupted transition
    struct Recovery {
        size_t robot;
        std::string transition;
        bool needed; // By the mission. Otherwise, it may only be in the way of the others
    };

    struct Planned {
        dss::SearchResult result;
        dss::Plan plan;
        bool optimal {false};
        std::vector<Recovery> recoveries;
    };

public:
    Coordinator() : Node("coordinator") {
        const auto names {declare_parameter("robots", std::vector<std::string> {})};
        if (names.empty()) throw std::invalid_argument("parameter 'robots': names of the robots expected");
        m_service_timeout = std::chrono::duration<double>(declare_parameter("service_timeout", 10.0));
        m_planning_timeout = std::chrono::duration<double>(declare_parameter("planning_timeout", 60.0));
        m_optimization_time = declare_parameter("optimization_time", 5.0);
        m_replan_optimization_time = declare_parameter("replan_optimization_time", 1.0);
        m_max_states = static_cast<size_t>(declare_parameter("max_states", 1'000'000));
        m_max_replans = static_cast<uint32_t>(declare_parameter("max_replans", 3));
        m_recovery_timeout = std::chrono::duration<double>(declare_parameter("recovery_timeout", 120.0));
        m_step_timeout_factor = declare_parameter("step_timeout_factor", 10.0);
        m_step_timeout_margin = declare_parameter("step_timeout_margin", 30.0);

        m_clients = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        const auto qos {rclcpp::ServicesQoS()};
        for (const auto &name: names) {
            const std::string prefix {"/" + name + "/"};
            m_robots.push_back({name,
                                create_client<msgs::srv::PrepareSearch>(prefix + "prepare_search", qos, m_clients),
                                create_client<msgs::srv::ExpandStates>(prefix + "expand_states", qos, m_clients),
                                create_client<msgs::srv::ComputeLocalPlan>(prefix + "compute_local_plan", qos, m_clients),
                                create_client<msgs::srv::ExpandEntries>(prefix + "expand_entries", qos, m_clients),
                                create_client<msgs::srv::ComputeTimedPlan>(prefix + "compute_timed_plan", qos, m_clients),
                                create_client<msgs::srv::FireTransition>(prefix + "fire_transition", qos, m_clients),
                                rclcpp_action::create_client<Perform>(this, prefix + "perform", m_clients)});
        }
        m_planning = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive); // Blocks while planning
        m_plan_service = create_service<msgs::srv::GetPlan>(
            "get_plan", [this](const std::shared_ptr<msgs::srv::GetPlan::Request> request,
                               std::shared_ptr<msgs::srv::GetPlan::Response> response) { getPlan(*request, *response); },
            qos, m_planning);
        m_execute_server = rclcpp_action::create_server<Execute>(
            this, "execute_mission",
            [this](const rclcpp_action::GoalUUID &, const std::shared_ptr<const Execute::Goal> &) {
                // Not reserved yet: if the answer cannot be sent to the client, rclcpp drops the goal without starting it
                if (!m_stop && !m_busy) return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
                RCLCPP_WARN(get_logger(), "mission refused: another one is being planned or executed");
                return rclcpp_action::GoalResponse::REJECT;
            },
            [](const std::shared_ptr<ExecuteHandle> &) { return rclcpp_action::CancelResponse::ACCEPT; },
            [this](const std::shared_ptr<ExecuteHandle> &handle) {
                if (m_busy.exchange(true)) { // A plan has been requested in the meantime
                    auto result {std::make_shared<Execute::Result>()};
                    result->message = "another mission is being planned or executed";
                    handle->abort(result);
                    return;
                }
                if (m_thread.joinable()) m_thread.join(); // The previous mission is over
                m_thread = std::thread([this, handle] { runMission(handle); });
            });
        RCLCPP_INFO(get_logger(), "Coordinator of %zu robots", m_robots.size());
    }

    ~Coordinator() override {
        m_stop = true;
        if (m_thread.joinable()) m_thread.join();
    }

private:
    // ---- Services of the robots
    template<typename Service>
    using Requests = std::vector<std::pair<size_t, std::shared_ptr<typename Service::Request>>>; // (robot, request)

    // Calls a service of several robots in parallel. @throws std::runtime_error if one fails or does not answer
    template<typename Service>
    std::vector<typename Service::Response::SharedPtr> call(typename rclcpp::Client<Service>::SharedPtr Robot::*client,
                                                            const Requests<Service> &requests) {
        using Client = rclcpp::Client<Service>;
        const auto deadline {std::chrono::steady_clock::now() + m_service_timeout};
        for (const auto &[robot, request]: requests) {
            if (!(m_robots[robot].*client)->wait_for_service(std::chrono::duration_cast<std::chrono::nanoseconds>(m_service_timeout))) {
                throw std::runtime_error("robot " + m_robots[robot].name + " is not available");
            }
        }
        std::vector<typename Client::FutureAndRequestId> futures;
        for (const auto &[robot, request]: requests) futures.push_back((m_robots[robot].*client)->async_send_request(request));
        std::vector<typename Service::Response::SharedPtr> responses;
        std::string error;
        for (size_t i {}; i < futures.size(); ++i) {
            const Robot &robot {m_robots[requests[i].first]};
            if (futures[i].future.wait_until(deadline) != std::future_status::ready) {
                (robot.*client)->remove_pending_request(futures[i]);
                error = "robot " + robot.name + " does not answer";
                continue;
            }
            responses.push_back(futures[i].future.get());
            if (!responses.back()->success) error = "robot " + robot.name + ": " + responses.back()->message;
        }
        if (!error.empty()) throw std::runtime_error(error);
        return responses;
    }

    // ---- Planning
    // @throws std::exception if a goal is invalid or a robot does not answer
    Planned plan(const std::vector<msgs::msg::RobotGoal> &goals, const Forbidden &forbidden,
                 const bool resume, const std::function<bool()> &cancelled) {
        using Goal = msgs::msg::RobotGoal;
        // Goals of each robot, all to be fulfilled
        std::vector<std::vector<dss::Goal>> given(m_robots.size());
        for (const auto &goal: goals) {
            const auto it {std::find_if(m_robots.begin(), m_robots.end(), [&goal](const Robot &r) { return r.name == goal.robot; })};
            if (it == m_robots.end()) throw std::invalid_argument("goal of an unknown robot '" + goal.robot + "'");
            given[static_cast<size_t>(it - m_robots.begin())].emplace_back(goal.condition, goal.type == Goal::LTL, goal.keep_moving);
        }
        std::vector<dss::Goal> combined;
        for (const auto &list: given) combined.push_back(dss::combineGoals(list));
        Requests<msgs::srv::PrepareSearch> prepare;
        for (size_t r {}; r < m_robots.size(); ++r) {
            auto request {std::make_shared<msgs::srv::PrepareSearch::Request>()};
            request->goal.robot = m_robots[r].name;
            request->goal.type = combined[r].ltl ? Goal::LTL : Goal::FINAL;
            request->goal.condition = combined[r].text;
            request->goal.keep_moving = combined[r].keep_moving;
            request->resume = resume;
            for (const auto &[robot, transition]: forbidden) if (robot == r) request->forbidden.push_back(transition);
            prepare.emplace_back(r, request);
        }
        dss::SearchProblem problem;
        std::vector<std::vector<double>> durations;
        std::vector<std::string> unfinished;
        for (const auto &response: call<msgs::srv::PrepareSearch>(&Robot::prepare, prepare)) {
            problem.initial.push_back(response->initial_state);
            problem.syncs.push_back(response->sync_transitions);
            durations.push_back(response->sync_durations);
            unfinished.push_back(response->unfinished);
        }
        problem.loops = std::any_of(combined.begin(), combined.end(), [](const dss::Goal &g) { return g.ltl; });
        problem.max_states = m_max_states;
        problem.timeout = m_planning_timeout;
        problem.cancelled = cancelled;
        problem.expand = [this](const std::vector<std::vector<uint32_t>> &states) {
            Requests<msgs::srv::ExpandStates> requests;
            for (size_t r {}; r < states.size(); ++r) {
                if (states[r].empty()) continue;
                requests.emplace_back(r, std::make_shared<msgs::srv::ExpandStates::Request>());
                requests.back().second->states = states[r];
            }
            const auto responses {call<msgs::srv::ExpandStates>(&Robot::expand, requests)};
            std::vector<std::vector<dss::Expansion>> result(states.size());
            for (size_t i {}; i < responses.size(); ++i) {
                for (const auto &expansion: responses[i]->expansions) {
                    auto &out {result[requests[i].first].emplace_back()};
                    out.goal = expansion.goal;
                    for (const auto &f: expansion.firings) out.firings.push_back({f.transition, f.target, f.accepting});
                }
            }
            return result;
        };
        Planned planned;
        planned.result = dss::search(problem);
        if (planned.result.status != dss::SearchResult::Status::found) return planned;

        Requests<msgs::srv::ComputeLocalPlan> local;
        for (size_t r {}; r < m_robots.size(); ++r) {
            local.emplace_back(r, std::make_shared<msgs::srv::ComputeLocalPlan::Request>());
            local.back().second->syncs = dss::project(planned.result.syncs, problem.syncs[r]);
            local.back().second->loop_syncs = dss::project(planned.result.loop, problem.syncs[r]);
            local.back().second->loop_state = planned.result.loop_states[r];
        }
        std::vector<dss::LocalPlan> local_plans;
        for (const auto &response: call<msgs::srv::ComputeLocalPlan>(&Robot::local_plan, local)) {
            auto &local_plan {local_plans.emplace_back()};
            for (const auto &step: response->steps) local_plan.steps.push_back({step.transition, step.duration, step.sync});
            for (const auto &step: response->loop) local_plan.loop.push_back({step.transition, step.duration, step.sync});
        }
        planned.plan = dss::mergePlans(planned.result.syncs, planned.result.loop, local_plans);
        const double time_limit {resume ? m_replan_optimization_time : m_optimization_time}; // The robots wait when replanning
        if (time_limit > 0 && !cancelled()) optimize(planned, problem, durations, time_limit);
        for (size_t r {}; r < m_robots.size(); ++r) {
            if (unfinished[r].empty()) continue;
            const auto &steps {planned.plan.steps};
            const auto first {std::find_if(steps.begin(), steps.end(), [r](const dss::PlanStep &s) {
                return std::find(s.robots.begin(), s.robots.end(), r) != s.robots.end();
            })};
            // Not needed if the robot begins by trying it again
            if (first != steps.end() && first->transition == unfinished[r]) continue;
            planned.recoveries.push_back({r, unfinished[r], first != steps.end() || !combined[r].text.empty()});
        }
        return planned;
    }

    // Minimises the durations of a plan. It is kept as it is if the optimisation fails
    void optimize(Planned &planned, const dss::SearchProblem &search, const std::vector<std::vector<double>> &durations,
                  const double time_limit) {
        dss::TimedProblem problem;
        problem.syncs = search.syncs;
        problem.durations = durations;
        problem.time_limit = time_limit;
        problem.max_states = std::min(problem.max_states, m_max_states);
        problem.cancelled = search.cancelled;
        problem.expand = [this](const std::vector<std::vector<uint32_t>> &entries) {
            Requests<msgs::srv::ExpandEntries> requests;
            for (size_t r {}; r < entries.size(); ++r) {
                if (entries[r].empty()) continue;
                requests.emplace_back(r, std::make_shared<msgs::srv::ExpandEntries::Request>());
                requests.back().second->entries = entries[r];
            }
            const auto responses {call<msgs::srv::ExpandEntries>(&Robot::expand_entries, requests)};
            std::vector<std::vector<dss::TimedExpansion>> result(entries.size());
            for (size_t i {}; i < responses.size(); ++i) {
                for (const auto &x: responses[i]->expansions) {
                    auto &out {result[requests[i].first].emplace_back()};
                    out.stop = x.stop;
                    out.loop_delay = x.loop_delay;
                    out.loop_period = x.loop_period;
                    out.exact = x.exact;
                    for (const auto &f: x.firings) out.firings.push_back({f.transition, f.target, f.delay, f.accepting_delay});
                }
            }
            return result;
        };
        problem.local_plans = [this](const std::vector<std::vector<dss::TimedChoice>> &choices,
                                     const std::vector<std::vector<dss::TimedChoice>> &loop) {
            const auto copy {[](const std::vector<dss::TimedChoice> &from, std::vector<msgs::msg::TimedChoice> &to) {
                for (const auto &c: from) {
                    auto &choice {to.emplace_back()};
                    choice.transition = c.transition;
                    choice.target = c.target;
                    choice.accepting = c.accepting;
                }
            }};
            Requests<msgs::srv::ComputeTimedPlan> requests;
            for (size_t r {}; r < choices.size(); ++r) {
                requests.emplace_back(r, std::make_shared<msgs::srv::ComputeTimedPlan::Request>());
                copy(choices[r], requests.back().second->choices);
                copy(loop[r], requests.back().second->loop);
            }
            std::vector<dss::LocalPlan> plans;
            for (const auto &response: call<msgs::srv::ComputeTimedPlan>(&Robot::timed_plan, requests)) {
                auto &plan {plans.emplace_back()};
                for (const auto &step: response->steps) plan.steps.push_back({step.transition, step.duration, step.sync});
                for (const auto &step: response->loop_steps) plan.loop.push_back({step.transition, step.duration, step.sync});
            }
            return plans;
        };
        try {
            planned.optimal = dss::improve(planned.plan, problem);
        } catch (const std::exception &e) {
            RCLCPP_WARN(get_logger(), "The durations are not minimised: %s", e.what());
        }
    }

    [[nodiscard]] msgs::msg::Plan toMsg(const dss::Plan &plan) const {
        msgs::msg::Plan msg;
        msg.makespan = plan.makespan;
        msg.period = plan.period;
        for (const auto &step: plan.steps) {
            auto &out {msg.steps.emplace_back()};
            out.id = static_cast<uint32_t>(msg.steps.size() - 1);
            out.transition = step.transition;
            for (const auto r: step.robots) out.robots.push_back(m_robots[r].name);
            out.start = step.start;
            out.duration = step.duration;
            out.loop = step.loop;
            out.predecessors.assign(step.predecessors.begin(), step.predecessors.end());
        }
        return msg;
    }

    void getPlan(const msgs::srv::GetPlan::Request &request, msgs::srv::GetPlan::Response &response) {
        if (m_busy.exchange(true)) {
            response.message = "another mission is being planned or executed";
            return;
        }
        const auto start {std::chrono::steady_clock::now()};
        try {
            const auto planned {plan(request.goals, {}, false, [this] { return m_stop || !rclcpp::ok(); })};
            response.success = planned.result.status == dss::SearchResult::Status::found;
            response.message = planned.result.message;
            response.plan = toMsg(planned.plan);
            response.optimal = planned.optimal;
            response.explored_states = planned.result.explored;
        } catch (const std::exception &e) {
            response.success = false;
            response.message = e.what();
        }
        response.planning_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        m_busy = false;
    }

    // ---- Execution
    struct Event {
        enum class Type { accepted, finished };
        Type type;
        size_t step, robot; // step: instance of the step
        bool success;
        std::string message;
        PerformHandle::SharedPtr handle;
    };

    // Events of the action clients. Shared with their callbacks, which may come after the end of the plan
    struct Events {
        std::mutex mutex;
        std::condition_variable condition;
        std::queue<Event> queue;

        void push(Event event) {
            {
                const std::lock_guard lock {mutex};
                queue.push(std::move(event));
            }
            condition.notify_one();
        }

        bool pop(Event &event, const std::chrono::milliseconds timeout) {
            std::unique_lock lock {mutex};
            if (!condition.wait_for(lock, timeout, [this] { return !queue.empty(); })) return false;
            event = std::move(queue.front());
            queue.pop();
            return true;
        }
    };

    struct Outcome {
        enum class Status { completed, step_failed, cancelled };
        Status status {Status::completed};
        Forbidden failed; // Transitions that failed, for each of their robots
        std::string message;
        uint32_t laps {};             // Completed by all the robots that loop
    };

    /*
     * Brings back the robots that are not where their marking tells, after an interrupted transition. Returns false if the
     * mission is cancelled. @throws std::runtime_error if a robot cannot be brought back
     */
    bool recover(const std::vector<Recovery> &recoveries, const std::shared_ptr<ExecuteHandle> &mission) {
        const auto events {std::make_shared<Events>()};
        for (const auto &[r, transition, _]: recoveries) {
            RCLCPP_INFO(get_logger(), "%s goes back to where it was before '%s'", m_robots[r].name.c_str(), transition.c_str());
            auto feedback {std::make_shared<Execute::Feedback>()};
            feedback->event = "recovering: " + transition + " [" + m_robots[r].name + "]";
            mission->publish_feedback(feedback);
            dss::PlanStep step;
            step.transition = transition;
            step.robots = {r};
            start(step, r, events, Perform::Goal::RECOVER);
        }
        std::map<size_t, PerformHandle::SharedPtr> handles;
        const auto cancel {[&] { for (const auto &[r, handle]: handles) if (handle) tryCancel(r, handle); }};
        std::string error;
        bool cancelled {false};
        size_t remaining {recoveries.size()};
        const auto deadline {now() + rclcpp::Duration(std::chrono::duration_cast<std::chrono::nanoseconds>(m_recovery_timeout))};
        std::optional<std::chrono::steady_clock::time_point> cancel_deadline;
        while (remaining) {
            if (m_stop || !rclcpp::ok()) return false;
            if (cancel_deadline) {
                if (std::chrono::steady_clock::now() > *cancel_deadline) break; // No answer to the cancellation
            } else if (now() > deadline) {
                error = "timeout";
                cancel();
                cancel_deadline = std::chrono::steady_clock::now() + m_cancel_timeout;
            }
            if (mission->is_canceling() && !cancelled) {
                cancelled = true;
                cancel();
                cancel_deadline = std::chrono::steady_clock::now() + m_cancel_timeout;
            }
            Event event;
            if (!events->pop(event, 100ms)) continue;
            if (event.type == Event::Type::accepted) {
                if (cancelled || !error.empty()) tryCancel(event.robot, event.handle);
                else handles.emplace(event.robot, event.handle);
                continue;
            }
            --remaining;
            handles[event.robot] = nullptr;
            if (event.success) continue;
            const bool needed {std::any_of(recoveries.begin(), recoveries.end(), [&event](const Recovery &x) {
                return x.robot == event.robot && x.needed;
            })};
            if (!needed) {
                RCLCPP_WARN(get_logger(), "%s is not where its marking tells (%s), the mission goes on without it",
                            m_robots[event.robot].name.c_str(), event.message.c_str());
            } else if (error.empty()) error = m_robots[event.robot].name + ": " + event.message;
        }
        if (cancelled) return false;
        if (!error.empty()) {
            throw std::runtime_error("a robot cannot go back to a known state (" + error + "); check it, then correct its marking with set_marking");
        }
        return true;
    }

    void tryCancel(const size_t robot, const PerformHandle::SharedPtr &handle) {
        try {
            m_robots[robot].perform->async_cancel_goal(handle);
        } catch (const std::exception &e) { // It has just finished
            RCLCPP_DEBUG(get_logger(), "%s: %s", m_robots[robot].name.c_str(), e.what());
        }
    }

    void start(const dss::PlanStep &step, const size_t id /* of the instance */, const std::shared_ptr<Events> &events,
               const uint8_t mode = Perform::Goal::PERFORM) {
        for (const auto r: step.robots) {
            Perform::Goal goal;
            goal.robot = m_robots[r].name;
            goal.transition = step.transition;
            goal.mode = mode;
            rclcpp_action::Client<Perform>::SendGoalOptions options;
            options.goal_response_callback = [events, id, r](const PerformHandle::SharedPtr &handle) {
                if (handle) events->push({Event::Type::accepted, id, r, true, "", handle});
                else events->push({Event::Type::finished, id, r, false, "refused by the robot", nullptr});
            };
            options.result_callback = [events, id, r](const PerformHandle::WrappedResult &result) {
                const bool success {result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success};
                events->push({Event::Type::finished, id, r, success, result.result ? result.result->message : "no result", nullptr});
            };
            if (m_robots[r].perform->wait_for_action_server(2s)) m_robots[r].perform->async_send_goal(goal, options);
            else events->push({Event::Type::finished, id, r, false, "the robot is not available", nullptr});
        }
    }

    /*
     * Executes a plan, repeating its loop (laps times, forever if laps is 0). Each robot follows its own steps, so the
     * robots only wait for each other in their common steps. A step is completed once all its robots have performed it; only then is it fired in their markings.
     * After a failure, the robots sharing the failed step are cancelled, the other running steps are finished and nothing
     * more is started: the markings are then those of a reachable state, from which the mission can be replanned.
     */
    Outcome execute(const dss::Plan &plan, const uint32_t laps, const uint32_t previous_laps,
                    const std::shared_ptr<ExecuteHandle> &mission) {
        constexpr size_t none {SIZE_MAX};
        // Progress of a robot in its steps
        struct Track {
            std::vector<size_t> steps, loop;
            size_t position {};
            uint32_t laps {};
            bool busy {false};
        };
        struct Running {
            size_t id {}; // Of the step. A step of a loop has a new instance at each lap
            std::map<size_t, PerformHandle::SharedPtr> pending; // Robots still performing it; handle once accepted
            rclcpp::Time deadline; // With the clock of the robots, which may be the one of a simulator, slowed down or paused
            std::chrono::steady_clock::time_point cancel_deadline; // Once cancelled
            bool failed {false}, cancelled {false};
        };
        const auto events {std::make_shared<Events>()};
        const auto message {toMsg(plan)};
        std::map<size_t, Running> running;
        size_t instances {};
        std::vector<char> completed(plan.steps.size(), 0);
        std::vector<Track> tracks(m_robots.size());
        for (size_t id {}; id < plan.steps.size(); ++id) {
            for (const auto r: plan.steps[id].robots) (plan.steps[id].loop ? tracks[r].loop : tracks[r].steps).push_back(id);
        }
        const auto next_step {[&](const Track &track) {
            if (track.position < track.steps.size()) return track.steps[track.position];
            if (track.loop.empty() || (laps && track.laps >= laps)) return none;
            return track.loop[track.position - track.steps.size()];
        }};
        Outcome outcome;
        const auto feedback {[&](const std::string &event) {
            RCLCPP_INFO(get_logger(), "%s", event.c_str());
            auto msg {std::make_shared<Execute::Feedback>()};
            msg->plan = message;
            for (size_t i {}; i < completed.size(); ++i) if (completed[i]) msg->completed.push_back(static_cast<uint32_t>(i));
            for (const auto &[_, step]: running) msg->running.push_back(static_cast<uint32_t>(step.id));
            msg->laps = previous_laps + outcome.laps;
            msg->event = event;
            mission->publish_feedback(msg);
        }};
        const auto describe {[&](const size_t id) {
            std::string text {plan.steps[id].transition + " ["};
            for (const auto r: plan.steps[id].robots) text += (text.back() == '[' ? "" : ", ") + m_robots[r].name;
            return text + "]";
        }};
        const auto cancel {[&](Running &step) {
            step.cancelled = true;
            step.cancel_deadline = std::chrono::steady_clock::now() + m_cancel_timeout;
            for (const auto &[r, handle]: step.pending) {
                if (handle) tryCancel(r, handle); // Otherwise, it is cancelled when it is accepted
            }
        }};
        const auto fail {[&](Running &step, const std::string &reason) {
            if (!step.failed && !step.cancelled) {
                if (outcome.status == Outcome::Status::completed) outcome.status = Outcome::Status::step_failed;
                for (const auto r: plan.steps[step.id].robots) outcome.failed.emplace(r, plan.steps[step.id].transition);
                outcome.message = describe(step.id) + " failed: " + reason;
                feedback(outcome.message);
            }
            step.failed = true;
            if (!step.cancelled) cancel(step);
        }};

        while (true) {
            if (m_stop || !rclcpp::ok()) {
                outcome.status = Outcome::Status::cancelled;
                return outcome;
            }
            if (mission->is_canceling() && outcome.status != Outcome::Status::cancelled) {
                outcome.status = Outcome::Status::cancelled;
                for (auto &[_, step]: running) cancel(step);
            }
            if (outcome.status == Outcome::Status::completed) {
                for (const auto &track: tracks) {
                    const size_t id {track.busy ? none : next_step(track)};
                    // It is started once it is the next step of all its robots
                    if (id == none || !std::all_of(plan.steps[id].robots.begin(), plan.steps[id].robots.end(), [&](const size_t r) {
                        return !tracks[r].busy && next_step(tracks[r]) == id;
                    })) continue;
                    const auto &step {plan.steps[id]};
                    const size_t instance {instances++};
                    auto &state {running[instance]};
                    state.id = id;
                    for (const auto r: step.robots) {
                        state.pending[r] = nullptr;
                        tracks[r].busy = true;
                    }
                    state.deadline = now() + rclcpp::Duration::from_seconds(m_step_timeout_margin + m_step_timeout_factor * step.duration);
                    feedback("started: " + describe(id));
                    start(step, instance, events);
                }
            }
            if (running.empty()) return outcome; // Completed, or nothing more is started

            for (auto &[_, step]: running) {
                if (!step.cancelled) {
                    if (now() > step.deadline) fail(step, "timeout");
                } else if (std::chrono::steady_clock::now() > step.cancel_deadline) {
                    // The state of a robot that does not answer is unknown: no automatic replanning
                    throw std::runtime_error(describe(step.id) + ": a robot does not answer to the cancellation");
                }
            }

            Event event;
            if (!events->pop(event, 100ms)) continue;
            const auto it {running.find(event.step)};
            if (it == running.end()) continue;
            Running &step {it->second};
            if (event.type == Event::Type::accepted) {
                // The result may have come first
                if (const auto pending {step.pending.find(event.robot)}; pending != step.pending.end()) {
                    pending->second = event.handle;
                    if (step.cancelled) tryCancel(event.robot, event.handle);
                }
                continue;
            }
            step.pending.erase(event.robot);
            if (!event.success) fail(step, m_robots[event.robot].name + ": " + event.message);
            if (!step.pending.empty()) continue;
            // All its robots have finished. A cancelled step that succeeded everywhere has been performed
            const bool success {!step.failed};
            const size_t id {step.id};
            const auto &planned {plan.steps[id]};
            running.erase(it);
            if (success) {
                Requests<msgs::srv::FireTransition> requests;
                for (const auto r: planned.robots) {
                    requests.emplace_back(r, std::make_shared<msgs::srv::FireTransition::Request>());
                    requests.back().second->transition = planned.transition;
                }
                call<msgs::srv::FireTransition>(&Robot::fire, requests);
                completed[id] = 1;
                for (const auto r: planned.robots) {
                    Track &track {tracks[r]};
                    track.busy = false;
                    if (++track.position == track.steps.size() + track.loop.size() && !track.loop.empty()) {
                        track.position = track.steps.size();
                        ++track.laps;
                    }
                }
                const uint32_t before {outcome.laps};
                outcome.laps = UINT32_MAX;
                for (const auto &track: tracks) if (!track.loop.empty()) outcome.laps = std::min(outcome.laps, track.laps);
                if (outcome.laps == UINT32_MAX) outcome.laps = 0; // No loop
                feedback("completed: " + describe(id));
                if (outcome.laps > before) feedback("lap " + std::to_string(previous_laps + outcome.laps) + " completed");
            }
        }
    }

    void runMission(const std::shared_ptr<ExecuteHandle> &handle) {
        auto result {std::make_shared<Execute::Result>()};
        const auto cancelled {[this, &handle] { return m_stop || !rclcpp::ok() || handle->is_canceling(); }};
        try {
            // With use_sim_time, the time is 0 until the first message of the simulator
            if (!get_clock()->wait_until_started(rclcpp::Duration(5s))) throw std::runtime_error("no time received from the simulator (/clock)");
            result->success = mission(handle, *result, cancelled);
        } catch (const std::exception &e) {
            result->message = e.what();
        }
        RCLCPP_INFO(get_logger(), "Mission %s", result->success ? "completed" : ("failed: " + result->message).c_str());
        m_busy = false; // Before the result: another mission may be requested as soon as it is received
        try {
            if (result->success) handle->succeed(result);
            else if (handle->is_canceling()) handle->canceled(result);
            else handle->abort(result);
        } catch (const std::exception &e) { // The context has been shut down
            RCLCPP_DEBUG(get_logger(), "result not sent: %s", e.what());
        }
    }

    bool mission(const std::shared_ptr<ExecuteHandle> &handle, Execute::Result &result, const std::function<bool()> &cancelled) {
        const auto &goal {*handle->get_goal()};
        Forbidden forbidden;
        uint32_t replans {}; // Since the last lap completed
        for (bool resume {false};; resume = true) { // When replanning, what has been done counts for the LTL goals
            auto planned {plan(goal.goals, forbidden, resume, cancelled)};
            if (planned.result.status == dss::SearchResult::Status::unreachable && !forbidden.empty()) {
                // No way around the transitions that failed: try them again
                RCLCPP_WARN(get_logger(), "No plan avoids the failed transitions, they are tried again");
                forbidden.clear();
                planned = plan(goal.goals, forbidden, true, cancelled);
            }
            if (planned.result.status != dss::SearchResult::Status::found) {
                result.message = planned.result.message;
                return false;
            }
            RCLCPP_INFO(get_logger(), "Plan of %zu steps, %.1f s, period %.1f s (%zu global states explored)", planned.plan.steps.size(),
                        planned.plan.makespan, planned.plan.period, planned.result.explored);
            if (!recover(planned.recoveries, handle)) {
                result.message = "cancelled";
                return false;
            }
            const auto outcome {execute(planned.plan, goal.laps ? goal.laps - result.laps : 0, result.laps, handle)};
            result.laps += outcome.laps;
            if (outcome.status == Outcome::Status::completed) return true;
            if (outcome.status == Outcome::Status::cancelled) {
                result.message = "cancelled";
                return false;
            }
            if (goal.laps && result.laps >= goal.laps) return true;
            if (outcome.laps) { // The mission goes on: an old failure neither counts nor forbids anything any more
                replans = 0;
                forbidden.clear();
            }
            if (replans >= m_max_replans) {
                result.message = outcome.message + " (no replanning left)";
                return false;
            }
            ++replans;
            ++result.replans;
            forbidden.insert(outcome.failed.begin(), outcome.failed.end());
        }
    }

    // More than what robot_node needs to give up on an action server: 7 s to send it the goal, then 5 s to cancel it
    static constexpr std::chrono::seconds m_cancel_timeout {15};
    std::chrono::duration<double> m_service_timeout {}, m_planning_timeout {}, m_recovery_timeout {};
    double m_optimization_time {}, m_replan_optimization_time {};
    size_t m_max_states {};
    uint32_t m_max_replans {};
    double m_step_timeout_factor {}, m_step_timeout_margin {};
    std::vector<Robot> m_robots;
    rclcpp::CallbackGroup::SharedPtr m_clients, m_planning;
    rclcpp::Service<msgs::srv::GetPlan>::SharedPtr m_plan_service;
    rclcpp_action::Server<Execute>::SharedPtr m_execute_server;
    std::atomic<bool> m_busy {false}, m_stop {false}; // Busy: a mission is being planned or executed
    std::thread m_thread;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    int code {0};
    try {
        const auto node {std::make_shared<Coordinator>()};
        rclcpp::executors::MultiThreadedExecutor executor {rclcpp::ExecutorOptions(), 4};
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("coordinator"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
