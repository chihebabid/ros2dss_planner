// Example of a performer: it simulates any transition, and can be asked to fail to see the mission replanned
#include <algorithm>
#include <chrono>
#include "ros2dss_planner/action_performer.hpp"

using namespace std::chrono_literals;

class ExamplePerformer : public ros2dss_planner::ActionPerformer {
public:
    ExamplePerformer() : ActionPerformer("example_performer", "perform_example"),
        m_duration(declare_parameter("duration", 1.0)),
        m_failing(declare_parameter("failing_transitions", std::vector<std::string> {})) {}
    ~ExamplePerformer() override { stop(); }

protected:
    bool perform(const Context &context, std::string &message) override {
        RCLCPP_INFO(get_logger(), "%s performs %s", context.robot.c_str(), context.transition.c_str());
        // Replace this loop by the real work: a Nav2 goal, a gripper command...
        const auto start {std::chrono::steady_clock::now()};
        while (true) {
            const double elapsed {std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()};
            if (elapsed >= m_duration) break;
            if (context.cancelled()) {
                message = "cancelled";
                return false;
            }
            context.progress(static_cast<float>(elapsed / m_duration));
            std::this_thread::sleep_for(50ms);
        }
        if (std::find(m_failing.begin(), m_failing.end(), context.transition) != m_failing.end()) {
            message = "simulated failure";
            return false;
        }
        return true;
    }

private:
    double m_duration;
    std::vector<std::string> m_failing;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ExamplePerformer>());
    rclcpp::shutdown();
    return 0;
}
