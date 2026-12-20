#ifndef ROS2DSS_PLANNER_GUI_MODEL_H
#define ROS2DSS_PLANNER_GUI_MODEL_H

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>
#include "Planner.h"

// What the interface handles, without Qt nor ROS
namespace gui {
    struct Step {
        std::string transition;
        std::vector<std::string> robots;
        double start {}, duration {};
        std::vector<uint32_t> predecessors;
        bool loop {false};

        bool operator==(const Step &) const = default;
    };

    struct PlanData {
        std::vector<Step> steps;
        double makespan {}, period {};

        [[nodiscard]] bool loops() const;
        bool operator==(const PlanData &) const = default;
    };

    // Answer to a request of a plan
    struct PlanInfo {
        bool success {false};
        std::string message;
        PlanData plan;
        bool optimal {false};
        uint64_t explored {};
        double seconds {};
    };

    enum class StepState { Pending, Running, Recovering, Completed, Failed, Interrupted };
    const char *toString(StepState state);

    // A plan being executed, or that has been
    struct Execution {
        PlanData plan;
        std::vector<StepState> states;
        uint32_t laps {}, replans {};
    };

    // ---- Goals
    enum class GoalType { Final, Patrol, Ltl };

    struct GoalRow {
        std::string robot;
        GoalType type {GoalType::Final};
        std::string expression; // Condition; conditions separated by commas (patrol); formula

        bool operator==(const GoalRow &) const = default;
    };

    struct Mission {
        std::vector<GoalRow> goals;
        uint32_t laps {}; // 0: until it is cancelled

        bool operator==(const Mission &) const = default;
    };

    // The goal given to the planner, as by the command "mission". @throws std::invalid_argument for a patrol without place
    dss::Goal toGoal(const GoalRow &row);

    struct Check {
        bool valid {false};
        std::string message; // Error, or details
    };

    // Uses Spot unless the goal is a final condition: it must not be called by several threads at once
    Check check(const GoalRow &row, const dss::RobotModule &module);
    // Name as it must be written in a formula: double-quoted if it is also an operator of Spot
    std::string quoted(const std::string &name);

    // YAML files. @throws std::exception
    void savePreset(const std::string &file, const Mission &mission);
    Mission loadPreset(const std::string &file);

    // ---- System file, the one given to planner.launch.py
    struct Pose {
        double x {}, y {}, yaw {};
    };

    struct Navigation {
        std::string frame {"map"}, base_frame {"base_link"}, action {"navigate_to_pose"};
        std::vector<std::pair<std::string, Pose>> poses;  // In the order of the file
        std::map<std::string, std::string> targets;       // Transition -> pose

        [[nodiscard]] const Pose *pose(const std::string &name) const;
        // Where a transition leads to, nullptr if it is not a move
        [[nodiscard]] const Pose *target(const std::string &transition) const;
    };

    struct Robot {
        std::string name, model_file;
        dss::RobotModule module;
        std::map<std::string, std::string> actions;       // Transition -> action server performing it
        std::optional<Navigation> navigation;
    };

    struct System {
        std::string file;
        std::vector<Robot> robots;
        uint32_t max_replans {3};
        double optimization_time {5}, replan_optimization_time {1};

        [[nodiscard]] int index(const std::string &robot) const; // -1 if it is unknown
        // Robots taking part in a transition of robot
        [[nodiscard]] std::vector<size_t> participants(size_t robot, const std::string &transition) const;
        // Names of the synchronisations, in the order of the robots
        [[nodiscard]] std::vector<std::string> syncs() const;
    };

    // @throws std::exception if a file is missing or malformed
    System loadSystem(const std::string &file);

    PlanData toPlanData(const dss::Plan &plan, const std::vector<std::string> &robots);
}
#endif
