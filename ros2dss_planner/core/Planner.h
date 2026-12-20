#ifndef ROS2DSS_PLANNER_PLANNER_H
#define ROS2DSS_PLANNER_PLANNER_H

#include <chrono>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "RobotModule.h"

namespace dss {
    /*
     * Search of the synchronisations fulfilling the goals, breadth-first on the products of local states (the names of the
     * metastates of ros2dss), built on the fly. It stops at
     *  - a product from which every robot can fulfil its goal alone: the local goals are independent inside a product; or
     *  - with LTL goals, a loop of products where every robot either progresses towards its goal, or takes no part while it
     *    can fulfil its goal alone.
     */
    struct SearchProblem {
        std::vector<uint32_t> initial;                // Initial local state of each robot
        std::vector<std::vector<std::string>> syncs;  // Synchronised transitions of each robot
        // Expands local states: states[robot] -> result[robot], in the same order. Each local state is asked once
        std::function<std::vector<std::vector<Expansion>>(const std::vector<std::vector<uint32_t>> &)> expand;
        bool loops {false};                           // Loops are searched for (a robot has an LTL goal)
        size_t max_states {1'000'000};
        std::chrono::duration<double> timeout {60};
        std::function<bool()> cancelled {};
    };

    struct SearchResult {
        enum class Status { found, unreachable, limit };
        Status status {Status::unreachable};
        std::string message;
        std::vector<std::string> syncs;               // Synchronisations to fire, in this order
        std::vector<std::string> loop;                // Then to repeat forever
        std::vector<uint32_t> loop_states;            // Local state of each robot at the beginning of the loop
        size_t explored {};
    };

    SearchResult search(const SearchProblem &problem);

    // Synchronisations of syncs in which a robot takes part, own being those of the robot
    std::vector<std::string> project(const std::vector<std::string> &syncs, const std::vector<std::string> &own);

    struct PlanStep {
        std::string transition;
        std::vector<size_t> robots;
        double start {}, duration {};
        std::vector<size_t> predecessors;             // Smaller indices (in the first lap)
        bool loop {false};                            // Repeated forever
    };

    /*
     * The steps of each robot are performed in their order, then its loop steps are repeated. The robots only wait for each
     * other in their common steps: independent robots loop at their own pace.
     */
    struct Plan {
        std::vector<PlanStep> steps;
        double makespan {};                           // End of the first lap, if there is a loop
        double period {};                             // Mean duration of a lap of the slowest robot, 0 without loop
    };

    // Merges the local plans of the robots into a partially ordered plan, each step starting as soon as possible
    Plan mergePlans(std::vector<std::string> syncs, std::vector<std::string> loop, std::vector<LocalPlan> local_plans);

    /*
     * Minimisation of the period of a plan, then of its duration, from the plan found by search().
     */
    struct TimedProblem {
        std::vector<std::vector<std::string>> syncs;       // Synchronised transitions of each robot
        std::vector<std::vector<double>> durations;        // Their durations, in the same order
        // Same as SearchProblem::expand, for entries
        std::function<std::vector<std::vector<TimedExpansion>>(const std::vector<std::vector<uint32_t>> &)> expand;
        // Local plans of the robots making these choices: (choices, then loop) of each robot
        std::function<std::vector<LocalPlan>(const std::vector<std::vector<TimedChoice>> &, const std::vector<std::vector<TimedChoice>> &)> local_plans;
        double time_limit {5};                             // In seconds; the best plan found is kept
        size_t max_states {200'000};
        std::function<bool()> cancelled {};
    };

    // Replaces plan by a better one if there is one. Returns true if the result is proven to have the minimal period, and the
    // minimal duration if it has no loop
    bool improve(Plan &plan, const TimedProblem &problem);

    // One goal fulfilling several ones of the same robot
    Goal combineGoals(const std::vector<Goal> &goals);

    // The whole planning in one process. goals: one per module. optimization: time spent to minimise the durations (s);
    // without it, the plan has the fewest synchronisations. To replan: forbidden transitions of each module (or empty), and
    // resume if the goals are the ones of the previous call (see RobotModule::prepare)
    SearchResult planMission(const std::vector<RobotModule *> &modules, const std::vector<Goal> &goals, Plan &plan,
                             double optimization = 0, bool *optimal = nullptr,
                             const std::vector<std::vector<std::string>> &forbidden = {}, bool resume = false,
                             const std::function<bool()> &cancelled = {});
}
#endif
