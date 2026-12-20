#include <algorithm>
#include "tracker.h"

namespace gui {
    MissionEvent parseEvent(const std::string &text) {
        MissionEvent event;
        // "t [r1, r2]" from begin; returns the position after it, npos if it is something else
        const auto step {[&](const size_t begin) {
            const auto open {text.find(" [", begin)}, close {text.find(']', begin)};
            if (open == std::string::npos || close == std::string::npos || close < open) return std::string::npos;
            event.transition = text.substr(begin, open - begin);
            for (size_t i {open + 2}; i < close;) {
                const auto end {std::min(text.find(", ", i), close)};
                event.robots.push_back(text.substr(i, end - i));
                i = end + 2;
            }
            return close + 1;
        }};
        for (const auto &[prefix, kind]: {std::pair {std::string("started: "), EventKind::Started}, {std::string("completed: "), EventKind::Completed},
                                          {std::string("recovering: "), EventKind::Recovering}}) {
            if (text.starts_with(prefix)) {
                if (step(prefix.size()) != std::string::npos) event.kind = kind;
                return event;
            }
        }
        if (text.starts_with("lap ")) {
            event.kind = EventKind::Lap;
            return event;
        }
        const auto after {step(0)};
        if (const std::string failed {" failed: "}; after != std::string::npos && text.compare(after, failed.size(), failed) == 0) {
            event.kind = EventKind::Failed;
            event.reason = text.substr(after + failed.size());
        } else {
            event.transition.clear();
            event.robots.clear();
        }
        return event;
    }

    void ExecutionTracker::reset() {
        m_execution = m_previous = {};
        m_started = m_failed = false;
        m_failure.clear();
        m_flags.clear(); // m_unfinished is kept: the robots are where the previous mission left them
    }

    void ExecutionTracker::closeRecoveries() {
        for (auto &state: m_execution.states) if (state == StepState::Recovering) state = StepState::Interrupted;
    }

    ExecutionTracker::Update ExecutionTracker::feedback(const PlanData &plan, const std::vector<uint32_t> &completed,
                                                        const std::vector<uint32_t> &running, const uint32_t laps, const std::string &text) {
        Update update;
        update.event = parseEvent(text);
        auto &event {update.event};
        if (event.kind == EventKind::Recovering) { // Its feedback has no plan: the next one is not started yet
            for (size_t i {}; i < m_execution.plan.steps.size(); ++i) {
                const auto &step {m_execution.plan.steps[i]};
                auto &state {m_execution.states[i]};
                if (step.transition == event.transition && (state == StepState::Failed || state == StepState::Interrupted || state == StepState::Running)
                    && std::find(step.robots.begin(), step.robots.end(), event.robots.front()) != step.robots.end()) {
                    state = m_flags[i] = StepState::Recovering;
                    break;
                }
            }
            for (const auto &robot: event.robots) m_unfinished.erase(robot);
            return update;
        }
        if (plan.steps.empty()) return update;

        // After a failure, nothing more is started in the same plan
        if (!m_started || !(plan == m_execution.plan) || (m_failed && event.kind == EventKind::Started)) {
            update.new_plan = true;
            const uint32_t replans {m_execution.replans + (m_started ? 1 : 0)};
            if (m_started) {
                closeRecoveries();
                m_previous = m_execution;
                update.ended_by = m_failure;
            }
            m_execution = {plan, {}, laps, replans};
            m_flags.clear();
            m_failed = false;
            m_failure.clear();
            m_started = true;
        }
        auto &states {m_execution.states};
        states.assign(plan.steps.size(), StepState::Pending);
        for (const auto i: completed) if (i < states.size()) states[i] = StepState::Completed;
        for (const auto i: running) if (i < states.size()) states[i] = StepState::Running;
        m_execution.laps = laps;
        if (event.kind == EventKind::Failed) {
            for (size_t i {}; i < states.size(); ++i) {
                if (states[i] == StepState::Running && plan.steps[i].transition == event.transition && plan.steps[i].robots == event.robots) {
                    m_flags[i] = StepState::Failed;
                }
            }
            if (!m_failed) m_failure = text;
            m_failed = true;
            for (const auto &robot: event.robots) m_unfinished[robot] = event.transition;
        } else if (event.kind == EventKind::Completed) {
            for (const auto &robot: event.robots) m_unfinished.erase(robot);
        } else if (event.kind == EventKind::Started) {
            for (const auto &robot: event.robots) {
                if (const auto it {m_unfinished.find(robot)}; it != m_unfinished.end() && it->second == event.transition) event.kind = EventKind::Retried;
            }
        }
        for (const auto &[i, state]: m_flags) states[i] = state;
        return update;
    }

    void ExecutionTracker::end() {
        closeRecoveries();
        for (size_t i {}; i < m_execution.states.size(); ++i) {
            if (m_execution.states[i] != StepState::Running) continue;
            m_execution.states[i] = StepState::Interrupted;
            for (const auto &robot: m_execution.plan.steps[i].robots) m_unfinished[robot] = m_execution.plan.steps[i].transition;
        }
    }
}
