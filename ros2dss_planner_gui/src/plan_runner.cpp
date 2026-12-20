#include <algorithm>
#include "plan_runner.h"

namespace gui {
    PlanRunner::PlanRunner(PlanData plan, const uint32_t laps) : m_plan(std::move(plan)), m_lap_count(laps) {
        m_states.assign(m_plan.steps.size(), StepState::Pending);
        for (size_t i {}; i < m_plan.steps.size(); ++i) {
            for (const auto &robot: m_plan.steps[i].robots) {
                auto &track {m_tracks[robot]};
                (m_plan.steps[i].loop ? track.loop : track.steps).push_back(i);
            }
        }
    }

    std::optional<size_t> PlanRunner::next(const Track &track) const {
        if (track.busy) return std::nullopt;
        if (track.position < track.steps.size()) return track.steps[track.position];
        if (track.loop.empty() || (m_lap_count && track.laps >= m_lap_count)) return std::nullopt;
        return track.loop[track.position - track.steps.size()];
    }

    void PlanRunner::startReady(std::vector<Event> &events) {
        if (m_failed) return;
        for (auto &[name, track]: m_tracks) {
            const auto id {next(track)};
            if (!id) continue;
            const auto &robots {m_plan.steps[*id].robots};
            if (!std::all_of(robots.begin(), robots.end(), [&](const std::string &r) { return next(m_tracks.at(r)) == id; })) continue;
            for (const auto &r: robots) m_tracks.at(r).busy = true;
            m_running[*id] = m_time;
            m_states[*id] = StepState::Running;
            events.push_back({Event::Kind::Started, *id});
            if (m_to_fail.contains(*id)) {
                failNow(*id, events);
                return;
            }
        }
    }

    void PlanRunner::complete(const size_t step, std::vector<Event> &events) {
        m_running.erase(step);
        m_states[step] = StepState::Completed;
        events.push_back({Event::Kind::Completed, step});
        for (const auto &r: m_plan.steps[step].robots) {
            auto &track {m_tracks.at(r)};
            track.busy = false;
            if (++track.position == track.steps.size() + track.loop.size() && !track.loop.empty()) {
                track.position = track.steps.size();
                ++track.laps;
            }
        }
        uint32_t laps {UINT32_MAX};
        for (const auto &[_, track]: m_tracks) if (!track.loop.empty()) laps = std::min(laps, track.laps);
        if (laps != UINT32_MAX && laps > m_laps) {
            m_laps = laps;
            events.push_back({Event::Kind::Lap, laps});
        }
    }

    void PlanRunner::failNow(const size_t step, std::vector<Event> &events) {
        m_running.erase(step);
        m_to_fail.erase(step);
        m_states[step] = StepState::Failed;
        m_failed = step;
        events.push_back({Event::Kind::Failed, step});
    }

    std::vector<PlanRunner::Event> PlanRunner::advance(double seconds) {
        std::vector<Event> events;
        startReady(events);
        // The number of events is limited: the steps of a loop may have no duration
        for (int i {}; i < 10000 && !m_running.empty(); ++i) {
            const auto first {std::min_element(m_running.begin(), m_running.end(), [this](const auto &a, const auto &b) {
                return a.second + m_plan.steps[a.first].duration < b.second + m_plan.steps[b.first].duration;
            })};
            const double wait {std::max(0., first->second + m_plan.steps[first->first].duration - m_time)};
            if (wait > seconds + 1e-9) break;
            m_time += wait;
            seconds -= wait;
            complete(first->first, events);
            startReady(events);
        }
        if (!m_running.empty()) m_time += std::max(0., seconds);
        return events;
    }

    std::optional<double> PlanRunner::nextCompletion() const {
        std::optional<double> result;
        for (const auto &[id, start]: m_running) {
            const double wait {std::max(0., start + m_plan.steps[id].duration - m_time)};
            if (!result || wait < *result) result = wait;
        }
        return result;
    }

    std::vector<PlanRunner::Event> PlanRunner::fail(const size_t step) {
        std::vector<Event> events;
        if (m_failed || step >= m_plan.steps.size()) return events;
        if (m_running.contains(step)) failNow(step, events);
        else m_to_fail.insert(step);
        return events;
    }

    bool PlanRunner::finished() const {
        if (!m_running.empty()) return false;
        return m_failed || std::all_of(m_tracks.begin(), m_tracks.end(), [this](const auto &t) { return !next(t.second); });
    }

    std::vector<size_t> PlanRunner::running() const {
        std::vector<size_t> result;
        for (const auto &[id, _]: m_running) result.push_back(id);
        return result;
    }

    double PlanRunner::progress(const size_t step) const {
        const auto it {m_running.find(step)};
        if (it == m_running.end()) return 0;
        const double duration {m_plan.steps[step].duration};
        return duration > 0 ? std::min(1., (m_time - it->second) / duration) : 1;
    }

    void PlanRunner::stop() {
        for (const auto &[id, _]: m_running) m_states[id] = StepState::Interrupted;
        m_running.clear();
    }
}
