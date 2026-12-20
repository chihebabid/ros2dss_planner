/*
 * Performs the moves of a robot with Nav2 (action NavigateToPose). Parameters:
 *   poses.<name>: [x, y, yaw]      in frame_id
 *   transitions.<transition>: name of the pose to reach
 *   base_frame: frame of the robot, to know where it is before a move
 * Run it in the namespace of the robot, as its Nav2.
 */
#include <cmath>
#include <map>
#include <mutex>
#include <optional>
#include <utility>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include "ros2dss_planner/action_performer.hpp"

using namespace std::chrono_literals;
using Navigate = nav2_msgs::action::NavigateToPose;
using geometry_msgs::msg::PoseStamped;

class Nav2Performer : public ros2dss_planner::ActionPerformer {
public:
    Nav2Performer() : ActionPerformer("nav2_performer", "navigate", rclcpp::NodeOptions()
                                      .allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true)) {
        const auto frame {text("frame_id", "map")};
        m_frame = frame;
        m_base_frame = text("base_frame", "base_link");
        m_behavior_tree = text("behavior_tree", "");
        std::map<std::string, rclcpp::Parameter> poses, transitions;
        get_parameters("poses", poses);
        get_parameters("transitions", transitions);
        for (const auto &[name, value]: poses) {
            std::vector<double> xyyaw; // A YAML list may only have integers
            if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
                const auto integers {value.as_integer_array()};
                xyyaw.assign(integers.begin(), integers.end());
            } else xyyaw = value.as_double_array();
            if (xyyaw.size() != 3) throw std::invalid_argument("poses." + name + ": [x, y, yaw] expected");
            PoseStamped pose;
            pose.header.frame_id = frame;
            pose.pose.position.x = xyyaw[0];
            pose.pose.position.y = xyyaw[1];
            pose.pose.orientation.z = std::sin(xyyaw[2] / 2);
            pose.pose.orientation.w = std::cos(xyyaw[2] / 2);
            m_poses[name] = pose;
        }
        for (const auto &[transition, pose]: transitions) {
            if (!m_poses.contains(pose.as_string())) {
                throw std::invalid_argument("transitions." + transition + ": unknown pose '" + pose.as_string() + "'");
            }
            m_targets[transition] = pose.as_string();
        }
        if (m_targets.empty()) throw std::invalid_argument("no transition to perform: parameters transitions.<name> expected");
        m_client = rclcpp_action::create_client<Navigate>(this, text("nav2_action", "navigate_to_pose"));
        RCLCPP_INFO(get_logger(), "%zu transitions performed by Nav2", m_targets.size());
    }

    ~Nav2Performer() override { stop(); }

protected:
    std::string refuse(const Perform::Goal &goal) override {
        return m_targets.contains(goal.transition) ? "" : "no pose is given for this transition";
    }

    bool perform(const Context &context, std::string &message) override {
        // When trying again, the robot may be anywhere: where it came from is still the beginning of the first attempt
        if (!context.retry || m_origin_of != context.transition) {
            m_origin_of = context.transition;
            m_origin.reset();
            m_moved = m_uncertain = false;
        }
        const auto &target {m_targets.at(context.transition)};
        RCLCPP_INFO(get_logger(), "%s: going to %s", context.transition.c_str(), target.c_str());
        if (!navigate(m_poses.at(target), context, true, message)) {
            RCLCPP_WARN(get_logger(), "%s: %s", context.transition.c_str(), message.c_str());
            return false;
        }
        m_here = m_poses.at(target);
        return true;
    }

    bool recover(const Context &context, std::string &message) override {
        if (m_origin_of != context.transition) {
            message = "the position of the robot before '" + context.transition + "' is not known";
            return false;
        }
        if (!m_moved) return true;
        if (!m_uncertain && m_origin) { // Nav2 may have failed without moving it, for instance if there is no path
            if (const auto pose {currentPose()}; pose && close(*pose, *m_origin)) {
                m_here = m_origin;
                m_moved = false;
                return true;
            }
        }
        if (!m_origin) {
            message = "the robot may have moved, and its position before '" + context.transition + "' is not known";
            return false;
        }
        RCLCPP_INFO(get_logger(), "Going back to where the robot was before %s", context.transition.c_str());
        const PoseStamped origin {*m_origin};
        if (!navigate(origin, context, false, message)) return false;
        m_here = origin;
        m_origin.reset();
        m_moved = m_uncertain = false;
        return true;
    }

private:
    std::string text(const std::string &name, const std::string &default_value) {
        return has_parameter(name) ? get_parameter(name).as_string() : declare_parameter(name, default_value);
    }

    // From TF, nothing if the robot is not localised
    std::optional<PoseStamped> currentPose() {
        try {
            const auto t {m_tf.lookupTransform(m_frame, m_base_frame, tf2::TimePointZero, tf2::durationFromSec(0.5))};
            if ((now() - t.header.stamp).seconds() > 2) return std::nullopt; // No longer published
            PoseStamped pose;
            pose.header.frame_id = m_frame;
            pose.pose.position.x = t.transform.translation.x;
            pose.pose.position.y = t.transform.translation.y;
            pose.pose.orientation = t.transform.rotation;
            return pose;
        } catch (const tf2::TransformException &e) {
            RCLCPP_WARN_ONCE(get_logger(), "The position of the robot is not known from TF: %s", e.what());
            return std::nullopt;
        }
    }

    static bool close(const PoseStamped &a, const PoseStamped &b) {
        const auto &p {a.pose.orientation}, &q {b.pose.orientation};
        const double dot {std::abs(p.x * q.x + p.y * q.y + p.z * q.z + p.w * q.w)}; // Cosine of half the angle
        return std::hypot(a.pose.position.x - b.pose.position.x, a.pose.position.y - b.pose.position.y) < 0.1 && dot > std::cos(0.1);
    }

    // Shared with the callbacks of Nav2, which may come after the end of a navigation
    struct Progress {
        std::mutex mutex;
        std::optional<PoseStamped> first_pose; // Where the robot was when it started
        float longest {}, progress {};         // Distance, and part of it done
    };

    // record_origin: the pose where the robot starts is the one to come back to
    bool navigate(const PoseStamped &target, const Context &context, const bool record_origin, std::string &message) {
        if (!m_client->wait_for_action_server(5s)) {
            message = "Nav2 is not available";
            return false;
        }
        Navigate::Goal goal;
        goal.pose = target;
        goal.pose.header.stamp = now();
        goal.behavior_tree = m_behavior_tree;
        const auto state {std::make_shared<Progress>()};
        rclcpp_action::Client<Navigate>::SendGoalOptions options;
        options.feedback_callback = [state](const auto &, const std::shared_ptr<const Navigate::Feedback> &feedback) {
            const std::lock_guard lock {state->mutex};
            if (!state->first_pose && !feedback->current_pose.header.frame_id.empty()) state->first_pose = feedback->current_pose;
            state->longest = std::max(state->longest, feedback->distance_remaining);
            // Nav2 gives 0 until the path is known
            if (feedback->distance_remaining > 0) {
                state->progress = std::max(state->progress, 1 - feedback->distance_remaining / state->longest);
            }
        };
        if (record_origin && !m_origin && !m_moved) { // If it is not known, it is given by the feedback
            m_origin = currentPose();
            if (!m_origin) m_origin = m_here;
        }
        const bool had_moved {m_moved};
        m_moved = true; // From now on, the goal may be accepted even if there is no answer
        const auto here {std::exchange(m_here, std::nullopt)};
        auto accepted {m_client->async_send_goal(goal, options)};
        if (accepted.wait_for(5s) != std::future_status::ready) {
            m_client->async_cancel_all_goals(); // It may be accepted later
            message = "Nav2 does not answer";
            m_uncertain = true;
            return false;
        }
        const auto handle {accepted.get()};
        if (!handle) {
            message = "goal refused by Nav2";
            m_moved = had_moved;
            m_here = here;
            return false;
        }
        auto future {m_client->async_get_result(handle)};
        std::optional<std::chrono::steady_clock::time_point> cancelled;
        while (future.wait_for(50ms) != std::future_status::ready) {
            if (record_origin && !m_origin) {
                const std::lock_guard lock {state->mutex};
                m_origin = state->first_pose;
            }
            if (!rclcpp::ok()) return false;
            if (!context.cancelled()) {
                const std::lock_guard lock {state->mutex};
                context.progress(state->progress);
            } else if (!cancelled) {
                m_client->async_cancel_goal(handle);
                cancelled = std::chrono::steady_clock::now();
            } else if (std::chrono::steady_clock::now() > *cancelled + 4s) { // Less than the time left by robot_node
                message = "Nav2 does not answer to the cancellation: the robot may still be moving";
                m_uncertain = true;
                RCLCPP_ERROR(get_logger(), "%s", message.c_str());
                return false;
            }
        }
        if (record_origin && !m_origin) {
            const std::lock_guard lock {state->mutex};
            m_origin = state->first_pose;
        }
        const auto result {future.get()};
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED: return true;
            case rclcpp_action::ResultCode::CANCELED: message = "navigation cancelled"; break;
            default:
                message = "navigation failed";
                if (result.result && result.result->error_code != Navigate::Result::NONE) {
                    message += " (error " + std::to_string(result.result->error_code)
                               + (result.result->error_msg.empty() ? "" : ": " + result.result->error_msg) + ")";
                }
        }
        return false;
    }

    std::string m_frame, m_base_frame, m_behavior_tree;
    tf2_ros::Buffer m_tf {get_clock()};
    tf2_ros::TransformListener m_tf_listener {m_tf}; // In its own thread
    std::map<std::string, PoseStamped> m_poses;
    std::map<std::string, std::string> m_targets; // Transition -> pose
    // Last move, and where the robot was before it. Only used by the thread performing the transitions
    std::string m_origin_of;
    std::optional<PoseStamped> m_origin;
    bool m_moved {false};              // It may have moved since the beginning of this move
    bool m_uncertain {false};          // Nav2 has not answered: the robot may still move
    std::optional<PoseStamped> m_here; // Where the last completed move ended, if nothing has been attempted since
    rclcpp_action::Client<Navigate>::SharedPtr m_client;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    int code {0};
    try {
        rclcpp::spin(std::make_shared<Nav2Performer>());
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("nav2_performer"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
