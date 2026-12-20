#ifndef ROS2DSS_PLANNER_GUI_TRACKER_H
#define ROS2DSS_PLANNER_GUI_TRACKER_H

#include <map>
#include <set>
#include "model.h"

namespace gui {
    enum class EventKind { Started, Retried, Completed, Failed, Recovering, Lap, Other };

    struct MissionEvent {
        EventKind kind {EventKind::Other};
        std::string transition;
        std::vector<std::string> robots;
        std::string reason; // Of a failure
    };

    // Reads the text of a feedback of ExecuteMission: "started: t [r1, r2]", "t [r1] failed: reason"...
    MissionEvent parseEvent(const std::string &text);

    /*
     * Follows a mission from its feedback: state of the steps of the current plan, and replannings (the feedback gives the
     * new plan, but does not tell that it is new).
     */
    class ExecutionTracker {
    public:
        struct Update {
            MissionEvent event;
            bool new_plan {false};
            std::string ended_by; // Failure that ended the previous plan, if it is a replanning
        };

        // Another mission begins
        void reset();
        Update feedback(const PlanData &plan, const std::vector<uint32_t> &completed, const std::vector<uint32_t> &running,
                        uint32_t laps, const std::string &event);
        // The mission is over: what was running has been interrupted
        void end();

        [[nodiscard]] const Execution &execution() const { return m_execution; }
        // The plan before the last replanning
        [[nodiscard]] const Execution &previous() const { return m_previous; }
        [[nodiscard]] bool started() const { return m_started; }

    private:
        void closeRecoveries();

        Execution m_execution, m_previous;
        bool m_started {false}, m_failed {false};
        std::string m_failure;
        std::map<size_t, StepState> m_flags; // Steps that failed or are recovered from, whatever the lists of the feedback tell
        std::map<std::string, std::string> m_unfinished; // Robot -> transition attempted but not completed
    };
}
#endif
