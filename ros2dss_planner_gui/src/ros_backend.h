#ifndef ROS2DSS_PLANNER_GUI_ROS_BACKEND_H
#define ROS2DSS_PLANNER_GUI_ROS_BACKEND_H

#include <atomic>
#include <optional>
#include <thread>
#include <QSet>
#include <QTimer>
#include <action_msgs/msg/goal_status_array.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros2dss_planner_msgs/action/execute_mission.hpp>
#include <ros2dss_planner_msgs/action/perform_transition.hpp>
#include <ros2dss_planner_msgs/msg/robot_state.hpp>
#include <ros2dss_planner_msgs/srv/fire_transition.hpp>
#include <ros2dss_planner_msgs/srv/get_plan.hpp>
#include <ros2dss_planner_msgs/srv/set_marking.hpp>
#include <tf2/buffer_core.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include "backend.h"
#include "tracker.h"

namespace gui {
    /*
     * The running nodes. The feedback and the status of the missions are read from the topics of the action, so that the
     * missions of the other clients (the command "mission") are followed as well.
     */
    class RosBackend : public Backend {
        Q_OBJECT

    public:
        RosBackend(std::shared_ptr<const System> system, QObject *parent);
        ~RosBackend() override;

        [[nodiscard]] bool live() const override { return true; }
        [[nodiscard]] bool missionActive() const override { return m_mission.has_value() || m_request; }
        [[nodiscard]] bool busy() const override { return m_planning || m_manual; }
        void start() override;
        void plan(const Mission &mission) override;
        void execute(const Mission &mission) override;
        void cancel() override;
        void setMarking(size_t robot, size_t place, uint32_t tokens) override;
        void perform(const std::vector<size_t> &robots, const std::string &transition, bool recover, bool fire) override;

    private:
        using Execute = ros2dss_planner_msgs::action::ExecuteMission;
        using Perform = ros2dss_planner_msgs::action::PerformTransition;
        using ExecuteHandle = rclcpp_action::ClientGoalHandle<Execute>;
        using PerformHandle = rclcpp_action::ClientGoalHandle<Perform>;
        using GoalId = rclcpp_action::GoalUUID;

        struct RobotLink {
            rclcpp_action::Client<Perform>::SharedPtr perform;
            rclcpp::Client<ros2dss_planner_msgs::srv::SetMarking>::SharedPtr set_marking;
            rclcpp::Client<ros2dss_planner_msgs::srv::FireTransition>::SharedPtr fire;
            std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
            tf2::BufferCore tf;
            std::atomic<int64_t> tf_time {0}; // Last transform received (steady clock, ns), 0: none
            bool pose_known {false};
            Health health;
        };

        // Runs function later in the thread of the interface, unless this object is destroyed
        template<typename Function>
        void later(Function function) { QMetaObject::invokeMethod(this, std::move(function), Qt::QueuedConnection); }
        void send(const Mission &mission, int attempt);
        void onFeedback(const Execute::Impl::FeedbackMessage &message);
        void onStatus(const action_msgs::msg::GoalStatusArray &message);
        void begin(const GoalId &id, bool own);
        void end(bool success, const QString &message);
        void onLog(const rcl_interfaces::msg::Log &message);
        void checkHealth();
        void checkPoses();
        void readParameters();
        void finishManual();

        std::shared_ptr<const System> m_system;
        rclcpp::Node::SharedPtr m_node;
        rclcpp::executors::SingleThreadedExecutor m_executor;
        std::thread m_thread;
        std::atomic<bool> m_spinning {false};
        rclcpp_action::Client<Execute>::SharedPtr m_execute;
        rclcpp::Client<ros2dss_planner_msgs::srv::GetPlan>::SharedPtr m_get_plan;
        std::shared_ptr<rclcpp::AsyncParametersClient> m_parameters;
        std::vector<rclcpp::SubscriptionBase::SharedPtr> m_subscriptions;
        std::vector<std::unique_ptr<RobotLink>> m_robots;
        QTimer m_health_timer, m_pose_timer;

        ExecutionTracker m_tracker;
        std::optional<GoalId> m_mission;       // Being executed
        std::optional<GoalId> m_tracked;       // Last one followed
        ExecuteHandle::SharedPtr m_own;        // Started from here
        uint32_t m_request {0};                // Sent, waiting for an answer; 0: none
        uint32_t m_requests {0};
        bool m_cancel_request {false};         // To be cancelled as soon as it is accepted
        uint32_t m_laps {};
        bool m_planning {false};
        uint32_t m_plan_request {0};
        bool m_coordinator {false};

        // Transitions performed by hand
        struct Manual {
            std::string transition;
            std::vector<size_t> robots;
            std::vector<PerformHandle::SharedPtr> handles;
            size_t remaining {};
            bool fire {false}, success {true}, cancelled {false};
        };
        std::shared_ptr<Manual> m_manual;
    };
}
#endif
