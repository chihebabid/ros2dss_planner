#ifndef ROS2DSS_PLANNER__ACTION_PERFORMER_HPP_
#define ROS2DSS_PLANNER__ACTION_PERFORMER_HPP_

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros2dss_planner_msgs/action/perform_transition.hpp>

namespace ros2dss_planner {
    /*
     * Base class of the nodes performing the transitions of a robot (the counterpart of ActionExecutorClient in
     * PlanSys2). It offers an action server PerformTransition; perform() runs in its own thread, one goal at a time.
     * A derived class must call stop() in its destructor.
     */
    class ActionPerformer : public rclcpp::Node {
    public:
        using Perform = ros2dss_planner_msgs::action::PerformTransition;
        using GoalHandle = rclcpp_action::ServerGoalHandle<Perform>;

        struct Context {
            std::string robot, transition;
            bool retry {false};                     // The previous attempt has not been completed
            std::function<bool()> cancelled;        // To be polled: perform() must then return soon
            std::function<void(float)> progress;    // From 0 to 1
        };

        ActionPerformer(const std::string &node_name, const std::string &action_name,
                        const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
        ~ActionPerformer() override;

    protected:
        // Performs the transition; returns whether it succeeded, with an explanation in message
        virtual bool perform(const Context &context, std::string &message) = 0;
        // Brings the robot back to where it was before context.transition, which has been attempted but not completed (failure,
        // cancellation, or failure of another robot). By default, a transition not completed is assumed to have no effect
        virtual bool recover(const Context &, std::string &) { return true; }
        // Reason to refuse a goal, empty to accept it
        virtual std::string refuse(const Perform::Goal &) { return {}; }
        [[nodiscard]] bool isBusy() const { return m_busy; }
        void stop();

    private:
        void run(const std::shared_ptr<GoalHandle> &handle);

        std::atomic<bool> m_busy {false}, m_stop {false};
        std::thread m_thread;
        rclcpp_action::Server<Perform>::SharedPtr m_server;
    };
}
#endif
