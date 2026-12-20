#include <cstdio>
#include <sstream>
#include <filesystem>
#include <gtest/gtest.h>
#include "net_layout.h"
#include "plan_runner.h"
#include "tracker.h"

using namespace gui;

namespace {
    const std::string examples {EXAMPLES};

    PlanData twoRobots() { // a then both in s; b waits
        return {{{"a", {"r1"}, 0, 2, {}, false}, {"b", {"r2"}, 0, 1, {}, false}, {"s", {"r1", "r2"}, 2, 3, {0, 1}, false}}, 5, 0};
    }

    dss::RobotModule net(const std::string &text) {
        std::istringstream stream {text};
        return dss::RobotModule::parse(stream);
    }
}

TEST(Model, LoadsTheExamples) {
    const auto system {loadSystem(examples + "/warehouse/system_nav2.yaml")};
    ASSERT_EQ(system.robots.size(), 3u);
    const auto &carrier {system.robots[0]};
    EXPECT_EQ(carrier.name, "carrier");
    EXPECT_DOUBLE_EQ(carrier.module.findTransition("go_point_b")->duration, 10);
    EXPECT_EQ(carrier.actions.at("go_shelf"), "navigate");
    ASSERT_TRUE(carrier.navigation);
    EXPECT_DOUBLE_EQ(carrier.navigation->target("go_shelf")->x, 3);
    EXPECT_EQ(carrier.navigation->target("pick"), nullptr);
    EXPECT_FALSE(system.robots[2].navigation);
    EXPECT_EQ(system.participants(0, "handover_a"), (std::vector<size_t> {0, 1}));
    EXPECT_EQ(system.participants(0, "go_point_a"), (std::vector<size_t> {0})); // Same name, but local
    EXPECT_EQ(system.syncs(), (std::vector<std::string> {"handover_a", "handover_b", "inspect"}));
    EXPECT_THROW(loadSystem(examples + "/missing.yaml"), std::exception);
}

TEST(Model, ChecksGoals) {
    const auto system {loadSystem(examples + "/warehouse/system.yaml")};
    const auto &carrier {system.robots[0].module};
    const auto valid {[&](const GoalType type, const std::string &text) { return check({"carrier", type, text}, carrier).valid; }};
    EXPECT_TRUE(valid(GoalType::Final, "at_base && parcels == 2"));
    EXPECT_FALSE(valid(GoalType::Final, "at_base &&"));
    EXPECT_FALSE(valid(GoalType::Final, "nowhere"));
    EXPECT_FALSE(valid(GoalType::Final, "go_shelf")); // A transition is not a condition on the last marking
    EXPECT_FALSE(valid(GoalType::Final, "  "));
    if (!dss::ltlAvailable()) GTEST_SKIP();
    EXPECT_TRUE(valid(GoalType::Patrol, "at_shelf, at_base"));
    EXPECT_FALSE(valid(GoalType::Patrol, " , "));
    EXPECT_FALSE(valid(GoalType::Patrol, "at_shelf, nowhere"));
    EXPECT_TRUE(valid(GoalType::Ltl, "G !go_point_b && F at_shelf"));
    EXPECT_FALSE(valid(GoalType::Ltl, "G F"));
    EXPECT_FALSE(valid(GoalType::Ltl, "X at_shelf"));
    EXPECT_FALSE(valid(GoalType::Ltl, "F at_shelf && G !at_shelf"));
    EXPECT_EQ(check({"carrier", GoalType::Final, "at_base nowhere"}, carrier).message.find("condition"), std::string::npos);
}

TEST(Model, ErrorsFitOnALine) {
    if (!dss::ltlAvailable()) GTEST_SKIP();
    const auto m {net("Places Marquage : 1; a End Transitions t End Input t [ a ] End Output t [ a ] End Sync End")};
    for (const char *text: {"G F", "a &&", "(a", "a b", "nowhere"}) {
        const auto result {check({"r", GoalType::Ltl, text}, m)};
        EXPECT_FALSE(result.valid) << text;
        EXPECT_FALSE(result.message.empty()) << text;
        EXPECT_EQ(result.message.find_first_of("\n^>"), std::string::npos) << result.message;
    }
}

TEST(Model, HintsToQuoteOperators) {
    if (!dss::ltlAvailable()) GTEST_SKIP();
    const auto m {net("Places Marquage : 1; F, a End Transitions t End Input t [ F ] End Output t [ a ] End Sync End")};
    const auto hint {check({"r", GoalType::Ltl, "G F a"}, m)};
    EXPECT_FALSE(hint.valid);
    EXPECT_NE(hint.message.find("\"F\""), std::string::npos);
    EXPECT_TRUE(check({"r", GoalType::Ltl, "G (a || \"F\")"}, m).valid);
    EXPECT_TRUE(check({"r", GoalType::Final, "F"}, m).valid); // Not a formula
    EXPECT_EQ(quoted("F"), "\"F\"");
    EXPECT_EQ(quoted("FF"), "FF");
}

TEST(Model, PresetsAreKept) {
    const Mission mission {{{"r1", GoalType::Final, "a && \"b\""}, {"r1", GoalType::Patrol, "a, b"}, {"r2", GoalType::Ltl, "G !c: #x"}}, 3};
    const std::string file {testing::TempDir() + "/preset.yaml"};
    savePreset(file, mission);
    EXPECT_EQ(loadPreset(file), mission);
    std::remove(file.c_str());
    EXPECT_THROW(savePreset("/nowhere/x.yaml", mission), std::exception);
}

TEST(Tracker, ReadsEvents) {
    const auto e {parseEvent("s [r1, r2] failed: r1: navigation failed (error 106)")};
    EXPECT_EQ(e.kind, EventKind::Failed);
    EXPECT_EQ(e.transition, "s");
    EXPECT_EQ(e.robots, (std::vector<std::string> {"r1", "r2"}));
    EXPECT_EQ(e.reason, "r1: navigation failed (error 106)");
    EXPECT_EQ(parseEvent("started: a [r1]").kind, EventKind::Started);
    EXPECT_EQ(parseEvent("lap 2 completed").kind, EventKind::Lap);
    EXPECT_EQ(parseEvent("something else").kind, EventKind::Other);
}

TEST(Tracker, FollowsAReplanning) {
    ExecutionTracker tracker;
    const auto plan {twoRobots()};
    EXPECT_TRUE(tracker.feedback(plan, {}, {0}, 0, "started: a [r1]").new_plan);
    EXPECT_FALSE(tracker.feedback(plan, {}, {0, 1}, 0, "started: b [r2]").new_plan);
    EXPECT_FALSE(tracker.feedback(plan, {}, {0, 1}, 0, "a [r1] failed: blocked").new_plan);
    EXPECT_EQ(tracker.execution().states[0], StepState::Failed);
    tracker.feedback(plan, {1}, {}, 0, "completed: b [r2]"); // The other one is finished first
    EXPECT_EQ(tracker.execution().states, (std::vector {StepState::Failed, StepState::Completed, StepState::Pending}));
    tracker.feedback({}, {}, {}, 0, "recovering: a [r1]");
    EXPECT_EQ(tracker.execution().states[0], StepState::Recovering);
    const auto update {tracker.feedback(plan, {}, {0}, 0, "started: a [r1]")}; // The same plan, tried again
    EXPECT_TRUE(update.new_plan);
    EXPECT_EQ(update.ended_by, "a [r1] failed: blocked");
    EXPECT_EQ(update.event.kind, EventKind::Started); // It has been recovered: not a retry
    EXPECT_EQ(tracker.execution().replans, 1u);
    EXPECT_EQ(tracker.previous().states[1], StepState::Completed);
    EXPECT_EQ(tracker.execution().states[1], StepState::Pending);
    tracker.end();
    EXPECT_EQ(tracker.execution().states[0], StepState::Interrupted);
    tracker.reset();
    EXPECT_EQ(tracker.feedback(plan, {}, {0}, 0, "started: a [r1]").event.kind, EventKind::Retried);
    EXPECT_EQ(tracker.execution().replans, 0u);
}

TEST(Runner, WaitsForBothRobots) {
    PlanRunner runner {twoRobots(), 0};
    EXPECT_EQ(runner.advance(0).size(), 2u);
    EXPECT_DOUBLE_EQ(*runner.nextCompletion(), 1);
    runner.advance(1.5);
    EXPECT_EQ(runner.states(), (std::vector {StepState::Running, StepState::Completed, StepState::Pending}));
    EXPECT_DOUBLE_EQ(runner.progress(0), 0.75);
    runner.advance(1);
    EXPECT_EQ(runner.states()[2], StepState::Running);
    EXPECT_FALSE(runner.finished());
    runner.advance(100);
    EXPECT_TRUE(runner.finished());
    EXPECT_DOUBLE_EQ(runner.time(), 5);
}

TEST(Runner, FinishesWhatRunsAfterAFailure) {
    PlanRunner runner {twoRobots(), 0};
    runner.advance(0);
    EXPECT_EQ(runner.fail(1).size(), 1u);
    EXPECT_FALSE(runner.finished()); // a is still running
    runner.advance(10);
    EXPECT_TRUE(runner.finished());
    EXPECT_EQ(runner.failedStep(), 1u);
    EXPECT_EQ(runner.states(), (std::vector {StepState::Completed, StepState::Failed, StepState::Pending}));
    PlanRunner later {twoRobots(), 0};
    later.fail(2);
    later.advance(10);
    EXPECT_EQ(later.failedStep(), 2u);
}

TEST(Runner, CountsLaps) {
    const PlanData plan {{{"in", {"r1"}, 0, 1, {}, false}, {"x", {"r1"}, 1, 1, {0}, true}, {"y", {"r1"}, 2, 1, {1}, true}}, 3, 2};
    PlanRunner runner {plan, 3};
    runner.advance(100);
    EXPECT_TRUE(runner.finished());
    EXPECT_EQ(runner.laps(), 3u);
    EXPECT_DOUBLE_EQ(runner.time(), 7);
    PlanRunner instant {{{{"x", {"r1"}, 0, 0, {}, true}}, 0, 0}, 0};
    instant.advance(1); // Must return
    EXPECT_FALSE(instant.finished());
}

// The plans of the planner lead to the goals, also after a failure
TEST(Runner, ExecutesPlans) {
    auto system {loadSystem(examples + "/warehouse/system.yaml")};
    std::vector<dss::RobotModule *> modules;
    std::vector<std::string> names;
    for (auto &r: system.robots) {
        modules.push_back(&r.module);
        names.push_back(r.name);
    }
    const std::vector<dss::Goal> goals {"at_base", "delivered", ""};
    std::vector<std::vector<std::string>> forbidden(3);
    for (bool resume: {false, true}) {
        dss::Plan plan;
        ASSERT_EQ(dss::planMission(modules, goals, plan, 1, nullptr, forbidden, resume).status, dss::SearchResult::Status::found);
        PlanRunner runner {toPlanData(plan, names), 0};
        if (!resume) {
            for (size_t i {}; i < runner.plan().steps.size(); ++i) {
                if (runner.plan().steps[i].transition != "handover_a") continue;
                runner.fail(i);
                forbidden[0] = forbidden[1] = {"handover_a"};
            }
            ASSERT_FALSE(forbidden[0].empty());
        }
        for (const auto &e: runner.advance(1000)) {
            if (e.kind != PlanRunner::Event::Kind::Completed) continue;
            for (const auto &r: runner.plan().steps[e.step].robots) {
                ASSERT_TRUE(modules[static_cast<size_t>(system.index(r))]->fire(runner.plan().steps[e.step].transition));
            }
        }
        EXPECT_TRUE(runner.finished());
        const auto &courier {system.robots[1].module};
        EXPECT_EQ(courier.marking().getTokens(static_cast<size_t>(courier.placeIndex("delivered"))), resume ? 1 : 0);
    }
}

TEST(Examples, AssemblyCell) {
    if (!dss::ltlAvailable()) GTEST_SKIP();
    const auto plan {[](const GoalRow &row, dss::Plan &result) {
        auto system {loadSystem(examples + "/assembly_cell/system.yaml")};
        std::vector<dss::RobotModule *> modules;
        std::vector<dss::Goal> goals(system.robots.size());
        for (auto &r: system.robots) modules.push_back(&r.module);
        const auto r {static_cast<size_t>(system.index(row.robot))};
        EXPECT_TRUE(check(row, system.robots[r].module).valid);
        goals[r] = toGoal(row);
        return dss::planMission(modules, goals, result, 2).status;
    }};
    dss::Plan one, production, none;
    EXPECT_EQ(plan({"shipper", GoalType::Ltl, "F unload"}, one), dss::SearchResult::Status::found);
    EXPECT_DOUBLE_EQ(one.makespan, 27);
    EXPECT_EQ(plan({"shipper", GoalType::Patrol, "unload"}, production), dss::SearchResult::Status::found);
    EXPECT_DOUBLE_EQ(production.period, 15); // Time the supplier needs to bring a part
    EXPECT_EQ(plan({"station_a", GoalType::Ltl, "F (used_by_supplier && used_by_shipper)"}, none), dss::SearchResult::Status::unreachable);
}

// The ones named impossible_... have no plan, all the others have one
TEST(Examples, Missions) {
    if (!dss::ltlAvailable()) GTEST_SKIP();
    size_t count {};
    for (const std::string name: {"/warehouse", "/patrol", "/assembly_cell"}) {
        for (const auto &entry: std::filesystem::directory_iterator(examples + name + "/missions")) {
            SCOPED_TRACE(entry.path().string());
            const auto mission {loadPreset(entry.path().string())};
            auto system {loadSystem(examples + name + "/system.yaml")};
            std::vector<dss::RobotModule *> modules;
            for (auto &r: system.robots) modules.push_back(&r.module);
            std::vector<std::vector<dss::Goal>> rows(modules.size());
            for (const auto &row: mission.goals) {
                ASSERT_GE(system.index(row.robot), 0);
                const auto r {static_cast<size_t>(system.index(row.robot))};
                EXPECT_TRUE(check(row, system.robots[r].module).valid) << row.expression;
                rows[r].push_back(toGoal(row));
            }
            std::vector<dss::Goal> goals;
            for (const auto &r: rows) goals.push_back(dss::combineGoals(r));
            dss::Plan plan;
            const bool impossible {entry.path().stem().string().starts_with("impossible_")};
            EXPECT_EQ(dss::planMission(modules, goals, plan, 1).status,
                      impossible ? dss::SearchResult::Status::unreachable : dss::SearchResult::Status::found);
            ++count;
        }
    }
    EXPECT_EQ(count, 23u);
}

// Whatever step fails, the mission is completed after one replanning, without this step if there is another way
TEST(Examples, AssemblyCellReplans) {
    if (!dss::ltlAvailable()) GTEST_SKIP();
    const std::set<std::string> no_other_way {"load", "assemble", "unload"};
    for (size_t failing {}, count {1}; failing < count; ++failing) {
        auto system {loadSystem(examples + "/assembly_cell/system.yaml")};
        std::vector<dss::RobotModule *> modules;
        std::vector<std::string> names;
        for (auto &r: system.robots) {
            modules.push_back(&r.module);
            names.push_back(r.name);
        }
        std::vector<dss::Goal> goals(modules.size());
        goals[static_cast<size_t>(system.index("shipper"))] = {"F unload", true};
        goals[static_cast<size_t>(system.index("supplier"))] = {"at_store"};
        const auto run {[&](PlanRunner &runner) {
            for (const auto &e: runner.advance(1000)) {
                if (e.kind != PlanRunner::Event::Kind::Completed) continue;
                const auto &step {runner.plan().steps[e.step]};
                for (const auto &r: step.robots) ASSERT_TRUE(modules[static_cast<size_t>(system.index(r))]->fire(step.transition));
            }
        }};
        dss::Plan plan;
        ASSERT_EQ(dss::planMission(modules, goals, plan, 2).status, dss::SearchResult::Status::found);
        count = plan.steps.size();
        const auto transition {plan.steps[failing].transition};
        PlanRunner first {toPlanData(plan, names), 0};
        first.fail(failing);
        run(first);
        std::vector<std::vector<std::string>> forbidden(modules.size());
        for (const auto r: plan.steps[failing].robots) forbidden[r].push_back(transition);
        dss::Plan second;
        const auto status {dss::planMission(modules, goals, second, 1, nullptr, forbidden, true).status};
        // There is a single way out of a station, as for the local steps: they can only be tried again
        if (no_other_way.contains(transition) || transition.find("_leave_") != std::string::npos) {
            EXPECT_EQ(status, dss::SearchResult::Status::unreachable) << transition;
            ASSERT_EQ(dss::planMission(modules, goals, second, 1, nullptr, {}, true).status, dss::SearchResult::Status::found) << transition;
        } else ASSERT_EQ(status, dss::SearchResult::Status::found) << transition;
        PlanRunner runner {toPlanData(second, names), 0};
        run(runner);
        EXPECT_TRUE(runner.finished());
        EXPECT_EQ(modules[0]->marking().getTokens(static_cast<size_t>(modules[0]->placeIndex("at_store"))), 1) << transition;
        EXPECT_EQ(modules[2]->marking().getTokens(static_cast<size_t>(modules[2]->placeIndex("at_depot"))), 1) << transition;
    }
}

TEST(Layout, NodesDoNotOverlap) {
    for (const char *file: {"/warehouse/system.yaml", "/patrol/system.yaml", "/assembly_cell/system.yaml"}) {
        for (const auto &robot: loadSystem(examples + file).robots) {
            const auto layout {layoutNet(robot.module)};
            ASSERT_EQ(layout.places.size(), robot.module.places().size());
            ASSERT_EQ(layout.transitions.size(), robot.module.transitions().size());
            auto all {layout.places};
            all.insert(all.end(), layout.transitions.begin(), layout.transitions.end());
            for (size_t i {}; i < all.size(); ++i) {
                for (size_t j {}; j < i; ++j) {
                    EXPECT_TRUE(std::abs(all[i].x - all[j].x) > 50 || std::abs(all[i].y - all[j].y) > 50) << robot.name;
                }
            }
        }
    }
}
