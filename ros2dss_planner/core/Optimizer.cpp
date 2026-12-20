#include <algorithm>
#include <cmath>
#include <map>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include "Planner.h"

namespace dss {
    namespace {
        constexpr double epsilon {1e-6};
        using Product = std::vector<uint32_t>; // Entry of each robot
        using RobotSet = uint64_t;

        struct ProductHash {
            size_t operator()(const Product &p) const {
                size_t h {0xcbf29ce484222325ULL};
                for (const auto c: p) h = (h ^ c) * 1099511628211ULL;
                return h ^ (h >> 32);
            }
        };

        /*
         * Timed search on the products of entries. A label is a way to reach a product: the time each robot becomes available
         * there. A robot never has an interest in being late, so a label whose robots are all available earlier than in
         * another one dominates it.
         */
        class Optimizer {
        public:
            explicit Optimizer(const TimedProblem &problem)
                : m_problem(problem), m_robots(problem.syncs.size()), m_start(Clock::now()), m_entries(m_robots), m_reverse(m_robots),
                  m_returns(m_robots) {
                std::map<std::string, std::map<size_t, double>> members;
                for (size_t r {}; r < m_robots; ++r) {
                    for (size_t i {}; i < problem.syncs[r].size(); ++i) members[problem.syncs[r][i]][r] = problem.durations[r][i];
                }
                for (const auto &[name, robots]: members) {
                    m_index[name] = m_syncs.size();
                    auto &sync {m_syncs.emplace_back()};
                    sync.name = name;
                    for (const auto &[r, duration]: robots) {
                        sync.members.push_back(r);
                        sync.duration = std::max(sync.duration, duration);
                    }
                }
            }

            bool improve(Plan &plan) {
                explore();
                const bool has_loop {plan.period > 0 || std::any_of(plan.steps.begin(), plan.steps.end(), [](const PlanStep &s) { return s.loop; })};
                bool period_proven {true};
                double period {};
                Cycle cycle;
                if (has_loop) {
                    period = plan.period;
                    period_proven = minimisePeriod(period, cycle);
                }
                // Products where the robots may finish, and the time each one then needs
                Target target;
                target.period = period;
                if (!cycle.steps.empty()) {
                    Product product {cycle.start};
                    for (const auto &step: cycle.steps) {
                        target.products.push_back(product);
                        for (const auto &m: step.moves) {
                            product[m.robot] = m.target;
                            target.looping |= RobotSet {1} << m.robot;
                        }
                    }
                }
                std::vector<Step> steps;
                double makespan {has_loop ? never : plan.makespan};
                const bool makespan_proven {minimiseMakespan(target, makespan, steps)};
                if (!m_reached && !has_loop) return makespan_proven; // The plan was already the best one
                if (!m_reached) return false;

                if (!cycle.steps.empty()) { // The loop begins where it is reached
                    const auto at {std::find(target.products.begin(), target.products.end(), m_end) - target.products.begin()};
                    std::rotate(cycle.steps.begin(), cycle.steps.begin() + at, cycle.steps.end());
                }
                std::vector<std::string> syncs, loop;
                std::vector<std::vector<TimedChoice>> choices(m_robots), loop_choices(m_robots);
                const auto add {[this](const std::vector<Step> &from, auto &names, auto &to) {
                    for (const auto &step: from) {
                        names.push_back(m_syncs[step.sync].name);
                        for (const auto &m: step.moves) to[m.robot].push_back({m_syncs[step.sync].name, m.target, m.accepting});
                    }
                }};
                add(steps, syncs, choices);
                add(cycle.steps, loop, loop_choices);
                Plan better {mergePlans(syncs, loop, m_problem.local_plans(choices, loop_choices))};
                const bool improved {better.period < plan.period - epsilon
                                     || (better.period <= plan.period + epsilon && better.makespan <= plan.makespan + epsilon)};
                if (improved) plan = std::move(better);
                // The duration before a loop is minimised too, but it is not the makespan (end of the first lap)
                return has_loop ? period_proven && plan.period <= period + epsilon : makespan_proven;
            }

        private:
            using Clock = std::chrono::steady_clock;

            struct Sync {
                std::string name;
                std::vector<size_t> members;
                double duration {};
            };
            struct Firing {
                uint32_t target;
                double delay, accepting_delay;
            };
            struct Entry {
                bool known {false};
                double finish {never};  // Time to stop or to enter its local loop
                double period {never};  // Of this loop, 0 if the robot stops
                std::map<size_t, std::vector<Firing>> firings; // Per synchronisation
            };
            struct Move {
                size_t robot;
                uint32_t target;
                double delay;
                bool accepting;
            };
            struct Step {
                size_t sync {};
                std::vector<Move> moves;
            };
            struct Cycle {
                Product start;
                std::vector<Step> steps;
            };
            struct Target {
                std::vector<Product> products; // Empty: wherever every robot can finish alone
                RobotSet looping {};           // Robots of the loop
                double period {};              // Local loops must not be longer
            };
            struct Reverse {
                uint32_t source;
                double cost, accepting_cost; // Synchronisation included
            };

            // ---- Exploration
            [[nodiscard]] double elapsed() const { return std::chrono::duration<double>(Clock::now() - m_start).count(); }
            [[nodiscard]] bool expired(const double share) const {
                return elapsed() > share * m_problem.time_limit || (m_problem.cancelled && m_problem.cancelled());
            }

            [[nodiscard]] const Entry &entry(const size_t robot, const uint32_t id) const { return m_entries[robot][id]; }

            // Expands the entries of these products that are not known yet
            void require(const std::vector<const Product *> &products) {
                std::vector<std::vector<uint32_t>> missing(m_robots);
                bool any {false};
                for (const auto *p: products) {
                    for (size_t r {}; r < m_robots; ++r) {
                        const uint32_t e {(*p)[r]};
                        if (e >= m_entries[r].size()) m_entries[r].resize(e + 1);
                        if (m_entries[r][e].known) continue;
                        m_entries[r][e].known = true;
                        missing[r].push_back(e);
                        any = true;
                    }
                }
                if (!any) return;
                const auto expansions {m_problem.expand(missing)};
                for (size_t r {}; r < m_robots; ++r) {
                    if (expansions.at(r).size() != missing[r].size()) throw std::runtime_error("incomplete expansion");
                    for (size_t i {}; i < missing[r].size(); ++i) {
                        const auto &x {expansions[r][i]};
                        m_exact = m_exact && x.exact;
                        uint32_t last {missing[r][i]};
                        for (const auto &f: x.firings) last = std::max(last, f.target);
                        if (last >= m_entries[r].size()) m_entries[r].resize(last + 1);
                        Entry &e {m_entries[r][missing[r][i]]};
                        e.finish = x.stop != never ? x.stop : x.loop_delay;
                        e.period = x.stop != never ? 0 : x.loop_period;
                        for (const auto &f: x.firings) e.firings[m_index.at(f.transition)].push_back({f.target, f.delay, f.accepting_delay});
                    }
                }
            }

            size_t nodeOf(const Product &p) {
                const auto [it, inserted] {m_nodes_index.try_emplace(p, m_nodes.size())};
                if (inserted) m_nodes.push_back(&it->first);
                return it->second;
            }

            // Calls f(step) for every synchronisation enabled in p. need: robots for which progressing on the way matters
            template<typename F>
            void successors(const Product &p, const RobotSet need, F f) const {
                for (size_t s {}; s < m_syncs.size(); ++s) {
                    const auto &members {m_syncs[s].members};
                    std::vector<std::vector<Move>> options;
                    for (const auto r: members) {
                        const auto &firings {entry(r, p[r]).firings};
                        const auto it {firings.find(s)};
                        if (it == firings.end()) break;
                        auto &list {options.emplace_back()};
                        for (const auto &x: it->second) {
                            const bool free {x.accepting_delay <= x.delay + epsilon}; // It progresses without being late
                            list.push_back({r, x.target, x.delay, free});
                            if (!free && x.accepting_delay != never && need >> r & 1) list.push_back({r, x.target, x.accepting_delay, true});
                        }
                    }
                    if (options.size() != members.size()) continue;
                    std::vector<size_t> choice(members.size(), 0);
                    Step step;
                    step.sync = s;
                    for (bool more {true}; more;) {
                        step.moves.clear();
                        for (size_t i {}; i < members.size(); ++i) step.moves.push_back(options[i][choice[i]]);
                        f(step);
                        more = false;
                        for (size_t i {}; i < members.size() && !more; ++i) {
                            if (++choice[i] < options[i].size()) more = true;
                            else choice[i] = 0;
                        }
                    }
                }
            }

            static Product after(Product p, const Step &step) {
                for (const auto &m: step.moves) p[m.robot] = m.target;
                return p;
            }

            // Products reached from the beginning, as many as the limits allow
            void explore() {
                nodeOf(Product(m_robots, 0));
                constexpr size_t batch {256};
                for (size_t done {}; done < m_nodes.size();) {
                    if (expired(0.4) || m_nodes.size() > m_problem.max_states) {
                        m_complete = false;
                        break;
                    }
                    const size_t end {std::min(m_nodes.size(), done + batch)};
                    require({m_nodes.begin() + static_cast<std::ptrdiff_t>(done), m_nodes.begin() + static_cast<std::ptrdiff_t>(end)});
                    for (; done < end; ++done) {
                        const Product p {*m_nodes[done]};
                        std::vector<size_t> next;
                        successors(p, 0, [&](const Step &step) { next.push_back(nodeOf(after(p, step))); });
                        std::sort(next.begin(), next.end());
                        next.erase(std::unique(next.begin(), next.end()), next.end());
                        m_successors.push_back(std::move(next));
                    }
                }
                for (size_t r {}; r < m_robots; ++r) {
                    m_reverse[r].resize(m_entries[r].size());
                    for (uint32_t e {}; e < m_entries[r].size(); ++e) {
                        for (const auto &[s, firings]: m_entries[r][e].firings) {
                            for (const auto &f: firings) {
                                m_reverse[r][f.target].push_back({e, f.delay + m_syncs[s].duration, f.accepting_delay + m_syncs[s].duration});
                            }
                        }
                    }
                }
            }

            // ---- Lower bounds, robot by robot: as if the others were always ready
            using Queue = std::priority_queue<std::pair<double, uint32_t>, std::vector<std::pair<double, uint32_t>>, std::greater<>>;

            // Shortest times from each entry to a finish of the robot. The entries that are not known may be anywhere: 0
            [[nodiscard]] std::vector<double> timesToFinish(const size_t robot, const std::vector<double> &finish) const {
                std::vector<double> times {finish};
                Queue queue;
                for (uint32_t e {}; e < times.size(); ++e) {
                    if (!entry(robot, e).known) times[e] = 0;
                    if (times[e] != never) queue.emplace(times[e], e);
                }
                while (!queue.empty()) {
                    const auto [time, e] {queue.top()};
                    queue.pop();
                    if (time > times[e]) continue;
                    for (const auto &arc: m_reverse[robot][e]) {
                        if (time + arc.cost < times[arc.source]) queue.emplace(times[arc.source] = time + arc.cost, arc.source);
                    }
                }
                return times;
            }

            // Shortest times to come back to anchor having progressed: [2 e + 1] if it has already progressed, [2 e] otherwise
            const std::vector<double> &timesToReturn(const size_t robot, const uint32_t anchor) {
                auto &cache {m_returns[robot]};
                if (const auto it {cache.find(anchor)}; it != cache.end()) return it->second;
                if (cache.size() * m_entries[robot].size() > 4'000'000) cache.clear(); // 64 MB
                std::vector<double> times(2 * m_entries[robot].size(), never);
                Queue queue;
                queue.emplace(times[2 * anchor + 1] = 0, 2 * anchor + 1);
                while (!queue.empty()) {
                    const auto [time, state] {queue.top()};
                    queue.pop();
                    if (time > times[state]) continue;
                    const auto relax {[&](const uint32_t source, const double cost) {
                        if (cost < times[source]) queue.emplace(times[source] = cost, source);
                    }};
                    for (const auto &arc: m_reverse[robot][state / 2]) {
                        if (state & 1) {
                            relax(2 * arc.source + 1, time + arc.cost);
                            relax(2 * arc.source, time + arc.accepting_cost);
                        } else relax(2 * arc.source, time + arc.cost);
                    }
                }
                return cache.emplace(anchor, std::move(times)).first->second;
            }

            // ---- Labels
            struct Label {
                size_t node;
                std::vector<double> times;  // When each robot is available
                RobotSet progressed, moved; // Only for the laps
                double work;                // Sum of the durations of what the robots do
                size_t parent;
                Step step;                  // From the parent
            };

            // Labels that are not dominated, for each product and robots having progressed and moved
            class Front {
            public:
                // False if label is dominated
                bool insert(const std::vector<Label> &labels, const Label &label, const size_t id) {
                    auto &ids {m_ids[{label.node, label.progressed, label.moved}]};
                    for (const auto i: ids) if (dominates(labels[i], label)) return false;
                    std::erase_if(ids, [&](const size_t i) {
                        if (!dominates(label, labels[i])) return false;
                        m_dominated.resize(std::max(m_dominated.size(), i + 1), 0);
                        m_dominated[i] = 1;
                        return true;
                    });
                    ids.push_back(id);
                    return true;
                }
                [[nodiscard]] bool isDominated(const size_t id) const { return id < m_dominated.size() && m_dominated[id]; }

            private:
                static bool dominates(const Label &a, const Label &b) {
                    if (a.work > b.work + epsilon) return false;
                    for (size_t r {}; r < a.times.size(); ++r) if (a.times[r] > b.times[r] + epsilon) return false;
                    return true;
                }
                struct Key {
                    size_t node;
                    RobotSet progressed, moved;
                    bool operator==(const Key &) const = default;
                };
                struct KeyHash {
                    size_t operator()(const Key &k) const {
                        return ((k.node * 1099511628211ULL) ^ k.progressed) * 1099511628211ULL ^ (k.moved * 0x9e3779b97f4a7c15ULL);
                    }
                };
                std::unordered_map<Key, std::vector<size_t>, KeyHash> m_ids;
                std::vector<char> m_dominated;
            };

            [[nodiscard]] Label fire(const Label &from, const size_t parent, const size_t node, const Step &step) const {
                Label next {node, from.times, from.progressed, from.moved, from.work, parent, step};
                double start {};
                bool first {true};
                for (const auto &m: step.moves) {
                    start = first ? from.times[m.robot] + m.delay : std::max(start, from.times[m.robot] + m.delay);
                    first = false;
                    next.work += m.delay + m_syncs[step.sync].duration;
                    next.moved |= RobotSet {1} << m.robot;
                    if (m.accepting) next.progressed |= RobotSet {1} << m.robot;
                }
                for (const auto &m: step.moves) next.times[m.robot] = start + m_syncs[step.sync].duration;
                return next;
            }

            static std::vector<Step> stepsTo(const std::vector<Label> &labels, const size_t last) {
                std::vector<Step> steps;
                for (size_t i {last}; i; i = labels[i].parent) steps.push_back(labels[i].step);
                std::reverse(steps.begin(), steps.end());
                return steps;
            }

            using Priority = std::pair<double, double>; // Duration, then work
            static bool better(const Priority &a, const Priority &b) {
                return a.first < b.first - epsilon || (a.first < b.first + epsilon && a.second < b.second - epsilon);
            }

            /*
             * Shortest way to a target (A*, with the bounds of the robots). best: duration of the known plan, improved on.
             * m_reached tells whether a way at least as good has been found, ending in m_end. Returns true if it is proven to
             * be the shortest one.
             */
            bool minimiseMakespan(const Target &target, double &best, std::vector<Step> &steps) {
                // Time each robot needs to finish from an entry
                const auto finish_of {[&](const size_t r, const uint32_t e) {
                    const Entry &x {entry(r, e)};
                    return x.known && x.period <= target.period + epsilon ? x.finish : never;
                }};
                std::vector<std::vector<double>> bounds;
                for (size_t r {}; r < m_robots; ++r) {
                    std::vector<double> finish(m_entries[r].size(), never);
                    if (target.products.empty()) {
                        for (uint32_t e {}; e < finish.size(); ++e) finish[e] = finish_of(r, e);
                    } else {
                        for (const auto &p: target.products) finish[p[r]] = target.looping >> r & 1 ? 0 : finish_of(r, p[r]);
                    }
                    bounds.push_back(timesToFinish(r, finish));
                }
                const auto bound {[&](const size_t r, const uint32_t e) { return e < bounds[r].size() ? bounds[r][e] : 0; }};
                std::unordered_map<size_t, char> targets;
                for (const auto &p: target.products) targets[nodeOf(p)] = 1;

                // First greedily, to find a good plan quickly, then exactly
                Priority found {best + 2 * epsilon, never};
                for (const double weight: {3.0, 1.0}) {
                    std::vector<Label> labels;
                    Front front;
                    std::priority_queue<std::pair<Priority, size_t>, std::vector<std::pair<Priority, size_t>>, std::greater<>> queue;
                    const auto add {[&](Label label) {
                        const Product &p {*m_nodes[label.node]};
                        Priority lower {0, label.work}, priority {0, label.work};
                        for (size_t r {}; r < m_robots; ++r) {
                            const double h {bound(r, p[r])};
                            if (h == never) return;
                            lower.first = std::max(lower.first, label.times[r] + h);
                            lower.second += h;
                            priority.first = std::max(priority.first, label.times[r] + weight * h);
                            priority.second += h;
                        }
                        if (!better(lower, found) || !front.insert(labels, label, labels.size())) return;
                        queue.emplace(priority, labels.size());
                        labels.push_back(std::move(label));
                    }};
                    add({nodeOf(Product(m_robots, 0)), std::vector<double>(m_robots, 0), 0, 0, 0, 0, {}});
                    bool interrupted {false};
                    for (size_t count {1}; !queue.empty(); ++count) {
                        if (labels.size() > 4 * m_problem.max_states || (count % 64 == 0 && expired(weight > 1 ? 0.8 : 1))) {
                            interrupted = true;
                            break;
                        }
                        const size_t id {queue.top().second};
                        queue.pop();
                        if (front.isDominated(id)) continue;
                        const Label label {labels[id]};
                        const Product p {*m_nodes[label.node]};
                        Priority lower {0, label.work};
                        for (size_t r {}; r < m_robots; ++r) {
                            lower.first = std::max(lower.first, label.times[r] + bound(r, p[r]));
                            lower.second += bound(r, p[r]);
                        }
                        if (!better(lower, found)) continue;
                        require({&p});
                        if (target.products.empty() || targets.contains(label.node)) {
                            Priority value {0, label.work};
                            for (size_t r {}; r < m_robots; ++r) {
                                const double finish {target.looping >> r & 1 ? 0 : finish_of(r, p[r])};
                                value.first = std::max(value.first, label.times[r] + finish);
                                value.second += finish;
                            }
                            if (value.first != never && better(value, found)) {
                                found = value;
                                steps = stepsTo(labels, id);
                                m_end = p;
                                m_reached = true;
                            }
                        }
                        successors(p, 0, [&](const Step &step) { add(fire(label, id, nodeOf(after(p, step)), step)); });
                    }
                    best = std::min(best, found.first);
                    if (!interrupted) return true; // Nothing better remains
                }
                return false;
            }

            // Mean duration of the laps, and offsets of the robots such that each lap takes at most this duration
            double periodOf(const std::vector<Step> &steps, std::vector<double> &offsets) const {
                constexpr int laps {60}; // A multiple of the usual numbers of laps after which the waits are the same
                std::vector<std::vector<double>> times {std::vector<double>(m_robots, 0)};
                RobotSet moved {};
                for (int lap {}; lap < 2 * laps; ++lap) {
                    Label label {0, times.back(), 0, 0, 0, 0, {}};
                    for (const auto &step: steps) label = fire(label, 0, 0, step);
                    moved = label.moved;
                    times.push_back(label.times);
                }
                double period {};
                for (size_t r {}; r < m_robots; ++r) period = std::max(period, (times[2 * laps][r] - times[laps][r]) / laps);
                offsets.assign(m_robots, 0);
                for (size_t r {}; r < m_robots; ++r) {
                    if (!(moved >> r & 1)) continue;
                    for (int lap {}; lap <= 2 * laps; ++lap) offsets[r] = std::max(offsets[r], times[static_cast<size_t>(lap)][r] - lap * period);
                }
                return period;
            }

            // Strongly connected components of the explored products (iterative Tarjan)
            [[nodiscard]] std::vector<size_t> components() const {
                const size_t n {m_successors.size()};
                constexpr size_t none {SIZE_MAX};
                std::vector<size_t> index(n, none), low(n, 0), component(n, none), stack;
                std::vector<std::pair<size_t, size_t>> calls;
                size_t next {}, count {};
                for (size_t root {}; root < n; ++root) {
                    if (index[root] != none) continue;
                    calls.emplace_back(root, 0);
                    while (!calls.empty()) {
                        const size_t v {calls.back().first};
                        if (calls.back().second == 0) {
                            index[v] = low[v] = next++;
                            stack.push_back(v);
                        }
                        if (calls.back().second < m_successors[v].size()) {
                            const size_t w {m_successors[v][calls.back().second++]};
                            if (w >= n) continue; // Not explored
                            if (index[w] == none) calls.emplace_back(w, 0);
                            else if (component[w] == none) low[v] = std::min(low[v], index[w]);
                            continue;
                        }
                        calls.pop_back();
                        if (!calls.empty()) low[calls.back().first] = std::min(low[calls.back().first], low[v]);
                        if (low[v] != index[v]) continue;
                        size_t w;
                        do {
                            w = stack.back();
                            stack.pop_back();
                            component[w] = count;
                        } while (w != v);
                        ++count;
                    }
                }
                return component;
            }

            /*
             * Shortest lap from a product back to it, the robots being available at these offsets: each robot taking part must
             * progress, the other ones must be able to finish alone. Returns false if there is none shorter than limit.
             */
            bool shortestLap(const size_t anchor, const std::vector<size_t> &component, const std::vector<double> &offsets,
                             const double limit, std::vector<Step> &steps) {
                const Product start {*m_nodes[anchor]};
                std::vector<const std::vector<double> *> returns;
                for (size_t r {}; r < m_robots; ++r) timesToReturn(r, start[r]);
                for (size_t r {}; r < m_robots; ++r) returns.push_back(&timesToReturn(r, start[r]));
                std::vector<Label> labels;
                Front front;
                std::priority_queue<std::pair<Priority, size_t>, std::vector<std::pair<Priority, size_t>>, std::greater<>> queue;
                const auto add {[&](Label label) {
                    const Product &p {*m_nodes[label.node]};
                    Priority lower {0, label.work};
                    for (size_t r {}; r < m_robots; ++r) {
                        const bool progressed {(label.progressed >> r & 1) != 0}, moved {(label.moved >> r & 1) != 0};
                        double h {(*returns[r])[2 * p[r] + progressed]};
                        if (moved) lower.second += h;
                        else h = std::min(h, entry(r, p[r]).period);
                        if (h == never) return;
                        lower.first = std::max(lower.first, label.times[r] - offsets[r] + h);
                    }
                    if (lower.first >= limit - epsilon || !front.insert(labels, label, labels.size())) return;
                    queue.emplace(lower, labels.size());
                    labels.push_back(std::move(label));
                }};
                add({anchor, offsets, 0, 0, 0, 0, {}});
                for (size_t count {1}; !queue.empty(); ++count) {
                    if (labels.size() > m_problem.max_states || (count % 64 == 0 && expired(0.8))) return false;
                    const size_t id {queue.top().second};
                    queue.pop();
                    if (front.isDominated(id)) continue;
                    const Label label {labels[id]};
                    if (label.node == anchor && label.moved && label.moved == label.progressed) {
                        bool finished {true};
                        for (size_t r {}; r < m_robots; ++r) {
                            if (!(label.moved >> r & 1) && entry(r, start[r]).period >= limit) finished = false;
                        }
                        if (finished) {
                            steps = stepsTo(labels, id);
                            return true;
                        }
                    }
                    const Product p {*m_nodes[label.node]};
                    successors(p, ~label.progressed, [&](const Step &step) {
                        const auto it {m_nodes_index.find(after(p, step))};
                        if (it == m_nodes_index.end() || it->second >= component.size() || component[it->second] != component[anchor]) return;
                        add(fire(label, id, it->second, step));
                    });
                }
                return false;
            }

            /*
             * Shortest period, not longer than best. cycle is empty if the robots fulfil their goals alone (or if no loop has
             * been found). Returns true if it is proven to be the shortest one.
             */
            bool minimisePeriod(double &best, Cycle &cycle) {
                // The local loops, then a lower bound for each product: each robot finishes alone, or comes back
                std::vector<std::pair<double, size_t>> anchors;
                for (size_t node {}; node < m_successors.size(); ++node) {
                    if (node % 16 == 0 && expired(0.6)) {
                        m_complete = false;
                        break;
                    }
                    const Product &p {*m_nodes[node]};
                    double alone {}, bound {};
                    for (size_t r {}; r < m_robots; ++r) {
                        const double own {entry(r, p[r]).period};
                        alone = std::max(alone, own);
                        bound = std::max(bound, own > 0 ? std::min(own, timesToReturn(r, p[r])[2 * p[r]]) : 0);
                    }
                    best = std::min(best, alone);
                    if (bound != never) anchors.emplace_back(bound, node);
                }
                std::sort(anchors.begin(), anchors.end());
                const double lower {anchors.empty() ? never : anchors[0].first};
                const auto component {components()};
                bool known {false}; // The best period is the one of cycle, or of local loops
                for (const auto &[bound, node]: anchors) {
                    if (bound >= best - (known ? epsilon : -epsilon) || expired(0.8)) break;
                    std::vector<double> offsets(m_robots, 0);
                    // The laps may overlap: a lap longer than the best period may have a shorter one
                    double limit {1.5 * best + 2 * epsilon};
                    for (std::vector<Step> steps; shortestLap(node, component, offsets, limit, steps);) {
                        double period {periodOf(steps, offsets)};
                        for (size_t r {}; r < m_robots; ++r) {
                            if (std::none_of(steps.begin(), steps.end(), [r](const Step &s) {
                                return std::any_of(s.moves.begin(), s.moves.end(), [r](const Move &m) { return m.robot == r; });
                            })) period = std::max(period, entry(r, (*m_nodes[node])[r]).period);
                        }
                        if (period >= best + (known ? -epsilon : epsilon)) break;
                        best = std::min(best, period);
                        known = true;
                        cycle = {*m_nodes[node], steps};
                        limit = best; // Again from the offsets of this loop: is there a shorter lap?
                    }
                }
                if (!known || isAlone(best)) cycle = {};
                return m_complete && m_exact && best <= lower + epsilon;
            }

            // Every robot can fulfil its goal alone with this period, from some product
            [[nodiscard]] bool isAlone(const double period) const {
                for (size_t node {}; node < m_successors.size(); ++node) {
                    bool ok {true};
                    for (size_t r {}; r < m_robots && ok; ++r) ok = entry(r, (*m_nodes[node])[r]).period <= period + epsilon;
                    if (ok) return true;
                }
                return false;
            }

            const TimedProblem &m_problem;
            size_t m_robots;
            Clock::time_point m_start;
            std::vector<Sync> m_syncs;
            std::map<std::string, size_t> m_index;
            std::vector<std::vector<Entry>> m_entries;            // Per robot
            std::vector<std::vector<std::vector<Reverse>>> m_reverse; // Per robot and entry reached
            std::vector<std::unordered_map<uint32_t, std::vector<double>>> m_returns; // Cache of timesToReturn()
            std::unordered_map<Product, size_t, ProductHash> m_nodes_index;
            std::vector<const Product *> m_nodes;                 // Keys of m_nodes_index
            std::vector<std::vector<size_t>> m_successors;        // Of the explored products
            bool m_complete {true}, m_exact {true};
            bool m_reached {false};
            Product m_end;
        };
    }

    bool improve(Plan &plan, const TimedProblem &problem) {
        if (problem.syncs.size() > 64) return false;
        return Optimizer(problem).improve(plan);
    }
}
