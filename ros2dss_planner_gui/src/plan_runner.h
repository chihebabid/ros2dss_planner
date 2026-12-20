#ifndef ROS2DSS_PLANNER_GUI_PLAN_RUNNER_H
#define ROS2DSS_PLANNER_GUI_PLAN_RUNNER_H

#include <optional>
#include <set>
#include "model.h"

namespace gui {
    /*
     * Simulates the execution of a plan by the coordinator, with a virtual clock. The rules are the same: each robot follows
     * its own steps, then repeats its loop; a step starts when it is the next one of all its robots; after a failure, the
     * running steps are finished and nothing more is started.
     */
    class PlanRunner {
    public:
        struct Event {
            enum class Kind { Started, Completed, Failed, Lap } kind;
            size_t step {}; // Number of laps completed for a lap
        };

        // laps: 0 to loop forever.
        PlanRunner(PlanData plan, uint32_t laps);

        // Starts what can be started, then lets the time pass. The events are in their order
        std::vector<Event> advance(double seconds);
        // Time before the end of a step, nothing if none is running
        [[nodiscard]] std::optional<double> nextCompletion() const;
        // Makes a step fail: now if it is running, otherwise when it starts
        std::vector<Event> fail(size_t step);

        [[nodiscard]] bool finished() const; // Or stopped by a failure
        [[nodiscard]] std::optional<size_t> failedStep() const { return m_failed; }
        [[nodiscard]] const std::vector<StepState> &states() const { return m_states; }
        [[nodiscard]] std::vector<size_t> running() const;
        [[nodiscard]] double progress(size_t step) const;
        [[nodiscard]] uint32_t laps() const { return m_laps; }
        [[nodiscard]] double time() const { return m_time; }
        [[nodiscard]] const PlanData &plan() const { return m_plan; }
        // What is running is interrupted
        void stop();

    private:
        struct Track {
            std::vector<size_t> steps, loop;
            size_t position {};
            uint32_t laps {};
            bool busy {false};
        };
        [[nodiscard]] std::optional<size_t> next(const Track &track) const;
        void startReady(std::vector<Event> &events);
        void complete(size_t step, std::vector<Event> &events);
        void failNow(size_t step, std::vector<Event> &events);

        PlanData m_plan;
        uint32_t m_lap_count, m_laps {};
        std::map<std::string, Track> m_tracks;
        std::map<size_t, double> m_running; // Step -> start
        std::set<size_t> m_to_fail;
        std::vector<StepState> m_states;
        std::optional<size_t> m_failed;
        double m_time {};
    };
}
#endif
