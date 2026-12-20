#include <algorithm>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include "model.h"

namespace gui {
    namespace {
        std::string trimmed(const std::string &text) {
            const auto first {text.find_first_not_of(" \t\n")};
            return first == std::string::npos ? "" : text.substr(first, text.find_last_not_of(" \t\n") - first + 1);
        }

        const std::set<std::string> &operators() {
            static const std::set<std::string> names {"F", "G", "X", "U", "R", "W", "M", "V", "true", "false", "xor"};
            return names;
        }

        // Names of the module that are read as operators, because they are not quoted
        std::string ambiguous(const std::string &text, const dss::RobotModule &module) {
            std::string result;
            const auto is_word {[](const char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; }};
            for (size_t i {}; i < text.size();) {
                if (text[i] == '"') {
                    const auto end {text.find('"', i + 1)};
                    if (end == std::string::npos) break;
                    i = end + 1;
                } else if (is_word(text[i])) {
                    const size_t start {i};
                    while (i < text.size() && is_word(text[i])) ++i;
                    const std::string word {text.substr(start, i - start)};
                    if (operators().contains(word) && (module.placeIndex(word) >= 0 || module.findTransition(word))) {
                        result = "'" + word + "' is read as an operator; write \"" + word + "\" (quoted) for the "
                                 + (module.placeIndex(word) >= 0 ? "place" : "transition") + " of this name";
                    }
                } else ++i;
            }
            return result;
        }

        const char *key(const GoalType type) {
            return type == GoalType::Final ? "final" : type == GoalType::Patrol ? "patrol" : "ltl";
        }
    }

    bool PlanData::loops() const {
        return std::any_of(steps.begin(), steps.end(), [](const Step &s) { return s.loop; });
    }

    const char *toString(const StepState state) {
        switch (state) {
            case StepState::Pending: return "Pending";
            case StepState::Running: return "Running";
            case StepState::Recovering: return "Recovering";
            case StepState::Completed: return "Completed";
            case StepState::Failed: return "Failed";
            case StepState::Interrupted: return "Interrupted";
        }
        return "";
    }

    dss::Goal toGoal(const GoalRow &row) {
        if (row.type == GoalType::Final) return {trimmed(row.expression)};
        if (row.type == GoalType::Ltl) return {trimmed(row.expression), true};
        std::string formula;
        std::istringstream conditions {row.expression};
        for (std::string condition; std::getline(conditions, condition, ',');) {
            if (condition = trimmed(condition); condition.empty()) continue;
            formula += (formula.empty() ? "G F (" : " && G F (") + condition + ")";
        }
        if (formula.empty()) throw std::invalid_argument("no place to patrol");
        return {formula, true, true};
    }

    std::string quoted(const std::string &name) { return operators().contains(name) ? '"' + name + '"' : name; }

    Check check(const GoalRow &row, const dss::RobotModule &module) {
        if (trimmed(row.expression).empty()) {
            return {false, row.type == GoalType::Final ? "condition to reach"
                           : row.type == GoalType::Patrol ? "places to visit again and again, separated by commas" : "LTL formula on the places and the transitions"};
        }
        try {
            const auto goal {toGoal(row)};
            if (!goal.ltl) {
                dss::parseCondition(goal.text, [&module](const std::string &name) { return module.placeIndex(name); });
                return {true, ""};
            }
            if (const auto hint {ambiguous(row.expression, module)}; !hint.empty()) return {false, hint};
            std::vector<std::string> transitions;
            for (const auto &t: module.transitions()) transitions.push_back(t.name);
            const auto automaton {dss::translateLtl(goal.text, module.places(), transitions)};
            // Limit of RobotModule::prepare()
            if (automaton.edges.size() > 254) return {false, "the automaton of this formula has more than 254 states"};
            if (std::none_of(automaton.accepting.begin(), automaton.accepting.end(), [](const char a) { return a; })) {
                return {false, "this formula can never be fulfilled"};
            }
            return {true, "automaton of " + std::to_string(automaton.edges.size()) + (automaton.edges.size() > 1 ? " states" : " state")};
        } catch (const std::exception &e) {
            std::string message {e.what()};
            // The text is already visible: "condition '...', position 3: reason", "formula '...': reason"
            for (const char *prefix: {"condition '", "formula '"}) {
                if (!message.starts_with(prefix)) continue;
                if (const auto end {message.find("', position ")}; end != std::string::npos) message = message.substr(end + 3);
                else if (const auto colon {message.find("': ")}; colon != std::string::npos) message = message.substr(colon + 3);
                break;
            }
            // Spot shows each error under a copy of the formula: only the first reason is kept
            std::istringstream lines {message};
            for (std::string line; std::getline(lines, line);) {
                if (line = trimmed(line); !line.empty() && !line.starts_with(">>>") && line.find_first_not_of("^ ") != std::string::npos) return {false, line};
            }
            return {false, trimmed(message)};
        }
    }

    void savePreset(const std::string &file, const Mission &mission) {
        YAML::Emitter out;
        out << YAML::BeginMap << YAML::Key << "laps" << YAML::Value << mission.laps << YAML::Key << "goals" << YAML::Value << YAML::BeginSeq;
        for (const auto &goal: mission.goals) {
            out << YAML::BeginMap << YAML::Key << "robot" << YAML::Value << goal.robot << YAML::Key << "type" << YAML::Value << key(goal.type)
                << YAML::Key << "goal" << YAML::Value << YAML::DoubleQuoted << goal.expression << YAML::EndMap;
        }
        out << YAML::EndSeq << YAML::EndMap;
        std::ofstream stream {file};
        stream << "# Mission of ros2dss_planner_gui. type: final (condition), patrol (conditions separated by commas) or ltl (formula)\n"
               << out.c_str() << "\n";
        if (!stream.flush()) throw std::runtime_error("cannot write " + file);
    }

    Mission loadPreset(const std::string &file) {
        const YAML::Node root {YAML::LoadFile(file)};
        if (!root.IsMap() || !root["goals"] || !root["goals"].IsSequence()) throw std::runtime_error(file + ": 'goals' expected");
        Mission mission;
        mission.laps = root["laps"].as<uint32_t>(0);
        for (const auto &node: root["goals"]) {
            const auto type {node["type"].as<std::string>("final")};
            if (type != "final" && type != "patrol" && type != "ltl") throw std::runtime_error(file + ": unknown type '" + type + "'");
            mission.goals.push_back({node["robot"].as<std::string>(),
                                     type == "final" ? GoalType::Final : type == "patrol" ? GoalType::Patrol : GoalType::Ltl,
                                     node["goal"].as<std::string>()});
        }
        return mission;
    }

    const Pose *Navigation::pose(const std::string &name) const {
        const auto it {std::find_if(poses.begin(), poses.end(), [&name](const auto &p) { return p.first == name; })};
        return it == poses.end() ? nullptr : &it->second;
    }

    const Pose *Navigation::target(const std::string &transition) const {
        const auto it {targets.find(transition)};
        return it == targets.end() ? nullptr : pose(it->second);
    }

    int System::index(const std::string &robot) const {
        const auto it {std::find_if(robots.begin(), robots.end(), [&robot](const Robot &r) { return r.name == robot; })};
        return it == robots.end() ? -1 : static_cast<int>(it - robots.begin());
    }

    std::vector<size_t> System::participants(const size_t robot, const std::string &transition) const {
        const auto *t {robots.at(robot).module.findTransition(transition)};
        if (!t || !t->sync) return {robot};
        std::vector<size_t> result;
        for (size_t r {}; r < robots.size(); ++r) {
            if (const auto *other {robots[r].module.findTransition(transition)}; other && other->sync) result.push_back(r);
        }
        return result;
    }

    std::vector<std::string> System::syncs() const {
        std::vector<std::string> result;
        for (const auto &robot: robots) {
            for (const auto &name: robot.module.syncTransitions()) {
                if (std::find(result.begin(), result.end(), name) == result.end()) result.push_back(name);
            }
        }
        return result;
    }

    System loadSystem(const std::string &file) {
        const YAML::Node root {YAML::LoadFile(file)};
        if (!root.IsMap() || !root["robots"] || !root["robots"].IsMap()) throw std::runtime_error(file + ": 'robots' expected");
        System system;
        system.file = std::filesystem::absolute(file).string();
        const auto directory {std::filesystem::path(system.file).parent_path()};
        for (const auto &entry: root["robots"]) {
            const auto name {entry.first.as<std::string>()};
            const YAML::Node &node {entry.second};
            try {
                if (!node["model"]) throw std::runtime_error("'model' expected");
                const std::string model {(directory / node["model"].as<std::string>()).string()};
                Robot robot {name, model, dss::RobotModule::load(model), {}, {}};
                if (const YAML::Node transitions {node["transitions"]}) {
                    for (const auto &t: transitions) {
                        const auto transition {t.first.as<std::string>()};
                        if (!robot.module.findTransition(transition)) throw std::runtime_error("unknown transition '" + transition + "'");
                        if (t.second["duration"]) robot.module.setDuration(transition, t.second["duration"].as<double>());
                        if (t.second["action"]) robot.actions[transition] = t.second["action"].as<std::string>();
                    }
                }
                if (const YAML::Node nav {node["navigation"]}) {
                    Navigation navigation;
                    navigation.frame = nav["frame_id"].as<std::string>(navigation.frame);
                    navigation.base_frame = nav["base_frame"].as<std::string>(navigation.base_frame);
                    navigation.action = nav["nav2_action"].as<std::string>(navigation.action);
                    for (const auto &p: nav["poses"]) {
                        const auto values {p.second.as<std::vector<double>>()};
                        if (values.size() != 3) throw std::runtime_error("pose '" + p.first.as<std::string>() + "': [x, y, yaw] expected");
                        navigation.poses.emplace_back(p.first.as<std::string>(), Pose {values[0], values[1], values[2]});
                    }
                    for (const auto &t: nav["transitions"]) {
                        const auto transition {t.first.as<std::string>()}, pose {t.second.as<std::string>()};
                        if (!robot.module.findTransition(transition)) throw std::runtime_error("unknown transition '" + transition + "'");
                        if (!navigation.pose(pose)) throw std::runtime_error("unknown pose '" + pose + "'");
                        navigation.targets[transition] = pose;
                        robot.actions.emplace(transition, "navigate"); // As planner.launch.py
                    }
                    robot.navigation = std::move(navigation);
                }
                system.robots.push_back(std::move(robot));
            } catch (const std::exception &e) {
                throw std::runtime_error(name + ": " + e.what());
            }
        }
        if (system.robots.empty()) throw std::runtime_error(file + ": no robot");
        if (const YAML::Node coordinator {root["coordinator"]}; coordinator && coordinator.IsMap()) {
            system.max_replans = coordinator["max_replans"].as<uint32_t>(system.max_replans);
            system.optimization_time = coordinator["optimization_time"].as<double>(system.optimization_time);
            system.replan_optimization_time = coordinator["replan_optimization_time"].as<double>(system.replan_optimization_time);
        }
        return system;
    }

    PlanData toPlanData(const dss::Plan &plan, const std::vector<std::string> &robots) {
        PlanData result;
        result.makespan = plan.makespan;
        result.period = plan.period;
        for (const auto &step: plan.steps) {
            auto &out {result.steps.emplace_back()};
            out.transition = step.transition;
            for (const auto r: step.robots) out.robots.push_back(robots.at(r));
            out.start = step.start;
            out.duration = step.duration;
            out.predecessors.assign(step.predecessors.begin(), step.predecessors.end());
            out.loop = step.loop;
        }
        return result;
    }
}
