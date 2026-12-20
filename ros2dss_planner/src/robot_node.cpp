/*
 * Node of one robot. It owns the module of the robot (its Petri net and its current marking): it answers the searches of
 * the coordinator, and performs the transitions of the plans, through the action server bound to each transition
 * (parameter transitions.<name>.action) or by simulating them. Run it in the namespace of the robot.
 */
#include <cmath>
#include <map>
#include <mutex>
#include "RobotModule.h"
#include "ros2dss_planner/action_performer.hpp"
#include <ros2dss_planner_msgs/msg/robot_state.hpp>
#include <ros2dss_planner_msgs/srv/compute_local_plan.hpp>
#include <ros2dss_planner_msgs/srv/compute_timed_plan.hpp>
#include <ros2dss_planner_msgs/srv/expand_entries.hpp>
#include <ros2dss_planner_msgs/srv/expand_states.hpp>
#include <ros2dss_planner_msgs/srv/fire_transition.hpp>
#include <ros2dss_planner_msgs/srv/prepare_search.hpp>
#include <ros2dss_planner_msgs/srv/set_marking.hpp>

using namespace std::chrono_literals;
namespace msgs = ros2dss_planner_msgs;

class RobotNode : public ros2dss_planner::ActionPerformer {
public:
    RobotNode() : ActionPerformer("robot", "perform", rclcpp::NodeOptions()
                                  .allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true)),
        m_module(dss::RobotModule::load(parameter<std::string>("model_file", ""))) {
        m_module.setMaxMarkings(static_cast<size_t>(parameter<int64_t>("max_markings", 1'000'000)));
        m_time_scale = number("time_scale", 1.0);
        m_learn_durations = parameter("learn_durations", true);
        m_client_group = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        std::map<std::string, rclcpp::Parameter> bindings;
        get_parameters("transitions", bindings);
        for (const auto &[name, value]: bindings) {
            const auto dot {name.rfind('.')};
            const std::string transition {name.substr(0, dot)}, field {dot == std::string::npos ? "" : name.substr(dot + 1)};
            if (!m_module.findTransition(transition)) throw std::invalid_argument("parameter transitions." + name + ": unknown transition");
            if (field == "duration") m_module.setDuration(transition, number("transitions." + name, 1.0));
            else if (field == "action") {
                m_performers[transition] = rclcpp_action::create_client<Perform>(this, value.as_string(), m_client_group);
            } else throw std::invalid_argument("parameter transitions." + name + ": 'duration' or 'action' expected");
        }

        m_state_pub = create_publisher<msgs::msg::RobotState>("state", rclcpp::QoS(1).transient_local());
        serve<msgs::srv::PrepareSearch>("prepare_search", [this](const auto &request, auto &response) {
            response.initial_state = m_module.prepare(
                dss::Goal {request.goal.condition, request.goal.type == msgs::msg::RobotGoal::LTL, request.goal.keep_moving},
                request.forbidden, request.resume);
            response.unfinished = m_unfinished;
            response.sync_transitions = m_module.syncTransitions();
            for (const auto &t: response.sync_transitions) response.sync_durations.push_back(m_module.findTransition(t)->duration);
        });
        serve<msgs::srv::ExpandStates>("expand_states", [this](const auto &request, auto &response) {
            for (const auto state: request.states) {
                const auto expansion {m_module.expand(state)};
                auto &out {response.expansions.emplace_back()};
                out.goal = expansion.goal;
                for (const auto &f: expansion.firings) {
                    auto &firing {out.firings.emplace_back()};
                    firing.transition = f.transition;
                    firing.target = f.target;
                    firing.accepting = f.accepting;
                }
            }
        });
        serve<msgs::srv::ComputeLocalPlan>("compute_local_plan", [this](const auto &request, auto &response) {
            dss::LocalPlan plan;
            if (!m_module.localPlan(request.syncs, request.loop_syncs, request.loop_state, plan)) throw std::runtime_error("no local plan");
            copySteps(plan.steps, response.steps);
            copySteps(plan.loop, response.loop);
        });
        serve<msgs::srv::ExpandEntries>("expand_entries", [this](const auto &request, auto &response) {
            for (const auto entry: request.entries) {
                const auto expansion {m_module.expandTimed(entry)};
                auto &out {response.expansions.emplace_back()};
                out.stop = expansion.stop;
                out.loop_delay = expansion.loop_delay;
                out.loop_period = expansion.loop_period;
                out.exact = expansion.exact;
                for (const auto &f: expansion.firings) {
                    auto &firing {out.firings.emplace_back()};
                    firing.transition = f.transition;
                    firing.target = f.target;
                    firing.delay = f.delay;
                    firing.accepting_delay = f.accepting_delay;
                }
            }
        });
        serve<msgs::srv::ComputeTimedPlan>("compute_timed_plan", [this](const auto &request, auto &response) {
            const auto choices_of {[](const auto &from) {
                std::vector<dss::TimedChoice> result;
                for (const auto &c: from) result.push_back({c.transition, c.target, c.accepting});
                return result;
            }};
            const auto plan {m_module.timedPlan(choices_of(request.choices), choices_of(request.loop))};
            copySteps(plan.steps, response.steps);
            copySteps(plan.loop, response.loop_steps);
        });
        serve<msgs::srv::FireTransition>("fire_transition", [this](const auto &request, auto &) {
            if (!m_module.fire(request.transition)) throw std::runtime_error("'" + request.transition + "' is not enabled");
            if (request.transition == m_unfinished) m_unfinished.clear();
            publishState();
        });
        serve<msgs::srv::SetMarking>("set_marking", [this](const auto &request, auto &) {
            if (isBusy()) throw std::runtime_error("a transition is being performed");
            if (request.places.size() != request.tokens.size()) throw std::runtime_error("one token count per place expected");
            dss::Marking marking {m_module.marking()};
            for (size_t i {}; i < request.places.size(); ++i) {
                const int place {m_module.placeIndex(request.places[i])};
                if (place < 0) throw std::runtime_error("unknown place '" + request.places[i] + "'");
                marking.setTokens(static_cast<size_t>(place), request.tokens[i]);
            }
            m_module.setMarking(marking);
            m_unfinished.clear(); // The real state is the one given
            publishState();
        });
        publishState();
        RCLCPP_INFO(get_logger(), "%s ready: %zu places, %zu transitions (%zu performed by an action server)", get_namespace(),
                    m_module.places().size(), m_module.transitions().size(), m_performers.size());
    }

    ~RobotNode() override { stop(); }

protected:
    std::string refuse(const Perform::Goal &goal) override {
        const std::lock_guard lock {m_mutex};
        if (goal.mode == Perform::Goal::RECOVER) return goal.transition == m_unfinished ? "" : "there is nothing to recover from";
        if (!m_unfinished.empty() && goal.transition != m_unfinished) return "'" + m_unfinished + "' has not been completed: recover first";
        return m_module.canFire(goal.transition) ? "" : "not enabled in the current marking";
    }

    // The marking is not changed here: the coordinator fires the transition once all its robots have performed it
    bool perform(const Context &context, std::string &message) override {
        const auto it {m_performers.find(context.transition)};
        return it == m_performers.end() ? simulate(context, message) : delegate(*it->second, Perform::Goal::PERFORM, context, message);
    }

    bool recover(const Context &context, std::string &message) override {
        // Only the transitions performed by an action server are recorded as unfinished
        if (!delegate(*m_performers.at(context.transition), Perform::Goal::RECOVER, context, message)) return false;
        const std::lock_guard lock {m_mutex};
        m_unfinished.clear();
        return true;
    }

private:
    template<typename T>
    T parameter(const std::string &name, const T &default_value) {
        return has_parameter(name) ? get_parameter(name).get_value<T>() : declare_parameter<T>(name, default_value);
    }

    // A YAML file may give an integer
    double number(const std::string &name, const double default_value) {
        if (!has_parameter(name)) return declare_parameter(name, default_value);
        const auto p {get_parameter(name)};
        return p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? static_cast<double>(p.as_int()) : p.as_double();
    }

    // Service whose exceptions are reported in its response
    template<typename Service, typename Function>
    void serve(const std::string &name, Function function) {
        m_services.push_back(create_service<Service>(name, [this, function](const std::shared_ptr<typename Service::Request> request,
                                                                            std::shared_ptr<typename Service::Response> response) {
            const std::lock_guard lock {m_mutex};
            try {
                function(*request, *response);
                response->success = true;
            } catch (const std::exception &e) {
                *response = typename Service::Response();
                response->success = false;
                response->message = e.what();
            }
        }));
    }

    static void copySteps(const std::vector<dss::LocalStep> &steps, std::vector<msgs::msg::LocalStep> &out) {
        for (const auto &step: steps) {
            auto &msg {out.emplace_back()};
            msg.transition = step.transition;
            msg.duration = step.duration;
            msg.sync = step.sync;
        }
    }

    void publishState() {
        msgs::msg::RobotState msg;
        msg.robot = get_namespace();
        for (size_t i {}; i < m_module.places().size(); ++i) {
            if (const uint32_t tokens {m_module.marking().getTokens(i)}; tokens) {
                msg.places.push_back(m_module.places()[i]);
                msg.tokens.push_back(tokens);
            }
        }
        m_state_pub->publish(msg);
    }

    bool simulate(const Context &context, std::string &message) {
        double duration;
        {
            const std::lock_guard lock {m_mutex};
            duration = m_module.findTransition(context.transition)->duration * m_time_scale;
        }
        const auto start {now()}; // Follows the clock of the simulator with use_sim_time, as the performers
        while (true) {
            const double elapsed {(now() - start).seconds()};
            if (elapsed >= duration) return true;
            if (context.cancelled()) {
                message = "cancelled";
                return false;
            }
            context.progress(static_cast<float>(elapsed / duration));
            std::this_thread::sleep_for(std::min(std::chrono::duration<double>(duration - elapsed), std::chrono::duration<double>(0.05)));
        }
    }

    bool delegate(rclcpp_action::Client<Perform> &client, const uint8_t mode, const Context &context, std::string &message) {
        if (!client.wait_for_action_server(2s)) {
            message = "no action server performs '" + context.transition + "'";
            return false;
        }
        Perform::Goal goal;
        goal.robot = context.robot;
        goal.transition = context.transition;
        goal.mode = mode;
        if (const std::lock_guard lock {m_mutex}; mode == Perform::Goal::PERFORM && context.transition == m_unfinished) {
            goal.mode = Perform::Goal::RETRY;
        }
        rclcpp_action::Client<Perform>::SendGoalOptions options;
        const auto progress {std::make_shared<std::atomic<float>>(0.f)};
        options.feedback_callback = [progress](const auto &, const auto &feedback) { *progress = feedback->progress; };
        auto accepted {client.async_send_goal(goal, options)};
        if (accepted.wait_for(5s) != std::future_status::ready || !accepted.get()) {
            message = "refused by its action server";
            return false;
        }
        const auto handle {accepted.get()};
        {
            const std::lock_guard lock {m_mutex};
            m_unfinished = context.transition; // Until it is fired: another robot may prevent a synchronisation
        }
        const auto start {now()};
        auto future {client.async_get_result(handle)};
        bool cancel_sent {false};
        std::chrono::steady_clock::time_point deadline;
        while (future.wait_for(50ms) != std::future_status::ready) {
            if (!context.cancelled()) {
                context.progress(*progress);
                continue;
            }
            if (!rclcpp::ok()) return false;
            if (!cancel_sent) {
                client.async_cancel_goal(handle);
                cancel_sent = true;
                deadline = std::chrono::steady_clock::now() + 5s;
            } else if (std::chrono::steady_clock::now() > deadline) {
                message = "its action server does not answer to the cancellation";
                return false;
            }
        }
        const auto result {future.get()};
        message = result.result->message;
        const bool success {result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success};
        // An attempt after an interrupted one begins somewhere else: its duration is not representative
        if (success && goal.mode == Perform::Goal::PERFORM) learn(context.transition, (now() - start).seconds());
        return success;
    }

    // The next plans use the mean duration of the transitions performed, the last ones weighing more. The declared duration is
    // only used until the first measure
    void learn(const std::string &transition, const double measure) {
        if (!m_learn_durations || m_time_scale <= 0) return;
        const std::lock_guard lock {m_mutex};
        auto &[count, mean] {m_measures[transition]};
        mean += (measure / m_time_scale - mean) * std::max(0.2, 1.0 / ++count); // Same scale as the simulated transitions
        m_module.setDuration(transition, std::max(0.1, std::round(10 * mean) / 10)); // Close values make the optimisation longer
        RCLCPP_INFO(get_logger(), "%s: %.1f s, %.1f s expected from now on", transition.c_str(), measure, mean);
    }

    std::mutex m_mutex; // Protects m_module and m_unfinished
    dss::RobotModule m_module;
    std::string m_unfinished; // Transition attempted by an action server, not completed
    double m_time_scale {1};
    bool m_learn_durations {true};
    std::map<std::string, std::pair<int, double>> m_measures; // Number and mean duration of the transitions performed
    rclcpp::CallbackGroup::SharedPtr m_client_group;
    std::map<std::string, rclcpp_action::Client<Perform>::SharedPtr> m_performers;
    std::vector<rclcpp::ServiceBase::SharedPtr> m_services;
    rclcpp::Publisher<msgs::msg::RobotState>::SharedPtr m_state_pub;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    int code {0};
    try {
        const auto node {std::make_shared<RobotNode>()};
        rclcpp::executors::MultiThreadedExecutor executor {rclcpp::ExecutorOptions(), 2};
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("robot"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
