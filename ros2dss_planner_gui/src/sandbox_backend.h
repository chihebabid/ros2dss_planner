#ifndef ROS2DSS_PLANNER_GUI_SANDBOX_BACKEND_H
#define ROS2DSS_PLANNER_GUI_SANDBOX_BACKEND_H

#include <atomic>
#include <set>
#include <QElapsedTimer>
#include <QTimer>
#include "backend.h"
#include "plan_runner.h"

namespace gui {
    // Plans in the process and simulates the execution, without ROS. The rules are those of the coordinator
    class SandboxBackend : public Backend {
        Q_OBJECT

    public:
        // system: with its own modules, changed by the execution
        SandboxBackend(System system, QObject *parent);
        ~SandboxBackend() override;

        [[nodiscard]] bool live() const override { return false; }
        [[nodiscard]] bool missionActive() const override { return m_active; }
        [[nodiscard]] bool busy() const override { return m_planning; }
        void start() override;
        void plan(const Mission &mission) override;
        void execute(const Mission &mission) override;
        void cancel() override;
        void setMarking(size_t robot, size_t place, uint32_t tokens) override;
        // Fires at once
        void perform(const std::vector<size_t> &robots, const std::string &transition, bool recover, bool fire) override;

        void setPlaying(bool playing);
        void setSpeed(double speed) { m_speed = speed; }
        void step();           // Until the end of the next step
        void fail(size_t step); // Of the current plan
        void resetMarkings();

    signals:
        void playingChanged(bool playing);

    private:
        struct Planned {
            PlanInfo info;
            dss::SearchResult::Status status {};
        };
        void setGoals(const Mission &mission);
        void compute(bool resume, double optimization, std::function<void(const Planned &)> done);
        void replan(bool resume);
        void handle(const std::vector<PlanRunner::Event> &events);
        void publish(bool new_plan = false, const Execution &previous = {}, const QString &reason = "");
        void publishMarking(size_t robot);
        void finishPlan();
        void end(bool success, const QString &message);
        void tick();
        void movePoses();

        std::shared_ptr<System> m_system; // Shared with the planning: not used here while m_planning
        std::vector<dss::Marking> m_initial;
        std::vector<dss::Goal> m_goals;
        std::shared_ptr<std::atomic<bool>> m_cancelled;
        bool m_planning {false}, m_active {false}, m_playing {true};
        std::optional<PlanRunner> m_runner;
        std::set<std::pair<size_t, std::string>> m_forbidden;
        uint32_t m_lap_count {}, m_laps {}, m_replans {}, m_consecutive_replans {};
        double m_speed {1};
        QTimer m_timer;
        QElapsedTimer m_clock;
        std::vector<std::optional<Pose>> m_poses; // Where the last move ended
    };
}
#endif
