#include "ros2dss_planner/action_performer.hpp"

namespace ros2dss_planner {
    ActionPerformer::ActionPerformer(const std::string &node_name, const std::string &action_name,
                                     const rclcpp::NodeOptions &options) : Node(node_name, options) {
        m_server = rclcpp_action::create_server<Perform>(
            this, action_name,
            [this](const rclcpp_action::GoalUUID &, const std::shared_ptr<const Perform::Goal> &goal) {
                const std::string reason {refuse(*goal)};
                if (!reason.empty()) RCLCPP_WARN(get_logger(), "'%s' refused: %s", goal->transition.c_str(), reason.c_str());
                // Not reserved yet: if the answer cannot be sent to the client, rclcpp drops the goal without starting it
                if (!reason.empty() || m_stop || m_busy) return rclcpp_action::GoalResponse::REJECT;
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [](const std::shared_ptr<GoalHandle> &) { return rclcpp_action::CancelResponse::ACCEPT; },
            [this](const std::shared_ptr<GoalHandle> &handle) {
                m_busy = true; // The goals are handled one by one
                if (m_thread.joinable()) m_thread.join(); // The previous goal is over
                m_thread = std::thread([this, handle] { run(handle); });
            });
    }

    ActionPerformer::~ActionPerformer() {
        stop();
    }

    void ActionPerformer::stop() {
        m_stop = true;
        if (m_thread.joinable()) m_thread.join();
    }

    void ActionPerformer::run(const std::shared_ptr<GoalHandle> &handle) {
        const auto cancelled {[this, &handle] { return m_stop || !rclcpp::ok() || handle->is_canceling(); }};
        const Context context {handle->get_goal()->robot, handle->get_goal()->transition, handle->get_goal()->mode == Perform::Goal::RETRY, cancelled, [&handle](const float p) {
            auto feedback {std::make_shared<Perform::Feedback>()};
            feedback->progress = p;
            handle->publish_feedback(feedback);
        }};
        auto result {std::make_shared<Perform::Result>()};
        try {
            result->success = handle->get_goal()->mode == Perform::Goal::RECOVER ? recover(context, result->message)
                                                                              : perform(context, result->message);
        } catch (const std::exception &e) {
            result->success = false;
            result->message = e.what();
        }
        m_busy = false; // Before the result: the next step may be requested as soon as it is received
        try {
            if (handle->is_canceling() && !result->success) handle->canceled(result);
            else if (result->success) handle->succeed(result);
            else handle->abort(result);
        } catch (const std::exception &e) { // The context has been shut down
            RCLCPP_DEBUG(get_logger(), "result not sent: %s", e.what());
        }
    }
}
