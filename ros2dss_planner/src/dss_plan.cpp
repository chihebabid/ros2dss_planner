// Offline planner: the same algorithm as the nodes, in one process and without ROS
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include "Planner.h"

int main(int argc, char *argv[]) {
    std::vector<dss::RobotModule> modules;
    std::vector<std::string> names;
    std::map<std::string, std::vector<dss::Goal>> goals;
    double optimization {5}; // s
    try {
        for (int i {1}; i < argc; ++i) {
            const std::string arg {argv[i]};
            if ((arg == "--goal" || arg == "--ltl" || arg == "--patrol") && i + 1 < argc) {
                const std::string goal {argv[++i]};
                const auto colon {goal.find(':')};
                if (colon == std::string::npos) throw std::invalid_argument("goal without robot: " + goal);
                std::string text {goal.substr(colon + 1)};
                if (arg == "--patrol") { // Each condition infinitely often
                    std::istringstream conditions {text};
                    text.clear();
                    for (std::string condition; std::getline(conditions, condition, ',');) {
                        text += (text.empty() ? "G F (" : " && G F (") + condition + ")";
                    }
                }
                goals[goal.substr(0, colon)].emplace_back(text, arg != "--goal", arg == "--patrol");
            } else if (arg == "--optimize" && i + 1 < argc) {
                optimization = std::stod(argv[++i]);
            } else {
                modules.push_back(dss::RobotModule::load(arg));
                names.push_back(std::filesystem::path(arg).stem());
            }
        }
        if (modules.empty() || goals.empty()) {
            std::cerr << "Usage: " << argv[0] << " <robot1.pn> <robot2.pn> ... --goal \"robot1: condition\" "
                      << "--ltl \"robot2: formula\" --patrol \"robot3: condition, condition\" ... [--optimize <seconds, 0: fewest synchronisations>]\n";
            return 2;
        }
        std::vector<dss::RobotModule *> pointers;
        std::vector<dss::Goal> conditions;
        for (size_t i {}; i < modules.size(); ++i) {
            pointers.push_back(&modules[i]);
            conditions.push_back(dss::combineGoals(goals[names[i]]));
        }
        if (goals.size() != names.size()) throw std::invalid_argument("goal of an unknown robot, or two files with the same name");
        dss::Plan plan;
        bool optimal {false};
        const auto result {dss::planMission(pointers, conditions, plan, optimization, &optimal)};
        std::cout << result.explored << " global states explored\n";
        if (result.status != dss::SearchResult::Status::found) {
            std::cout << "No plan: " << result.message << "\n";
            return 1;
        }
        bool loop {false};
        for (const auto &step: plan.steps) {
            if (step.loop && !loop) std::cout << "Then, repeated forever:\n";
            loop = step.loop;
            std::cout << std::fixed << std::setprecision(1) << std::setw(8) << step.start << "  " << step.transition << " [";
            for (size_t i {}; i < step.robots.size(); ++i) std::cout << (i ? ", " : "") << names[step.robots[i]];
            std::cout << "]\n";
        }
        std::cout << "Makespan: " << plan.makespan << " s" << (loop ? " (first lap)" : "") << "\n";
        if (loop) std::cout << "Period: " << plan.period << " s\n";
        if (optimal) std::cout << (loop ? "The period is proven minimal\n" : "The makespan is proven minimal\n");
    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 2;
    }
    return 0;
}
