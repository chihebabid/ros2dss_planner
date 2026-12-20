#include <algorithm>
#include <iterator>
#include <map>
#include <stdexcept>
#include <unordered_map>
#include "Planner.h"

namespace dss {
    namespace {
        using Product = std::vector<uint32_t>;

        struct ProductHash {
            size_t operator()(const Product &p) const {
                size_t h {0xcbf29ce484222325ULL};
                for (const auto c: p) h = (h ^ c) * 1099511628211ULL;
                return h ^ (h >> 32);
            }
        };

        using RobotSet = uint64_t;

        struct ProductArc {
            uint32_t target;
            uint32_t transition;
            RobotSet members, accepting; // Robots taking part, and those progressing towards their goal
        };

        /*
         * Loops of the graph of the products. A robot taking part forever in synchronisations must progress forever. So, in
         * a strongly connected component, the robots that never progress must not take part: their arcs are removed, and the
         * components of what remains are considered again.
         */
        class LoopFinder {
        public:
            // can_finish(node): robots able to fulfil their goal alone from this node
            LoopFinder(const std::vector<std::vector<ProductArc>> &arcs, const size_t robots, std::function<RobotSet(size_t)> can_finish)
                : m_arcs(arcs), m_all(robots == 64 ? ~RobotSet {} : (RobotSet {1} << robots) - 1), m_can_finish(std::move(can_finish)),
                  m_subset(arcs.size(), 0) {}

            // Finds a loop, without the robots that are not needed
            bool find(size_t &start, std::vector<uint32_t> &transitions) {
                Region all;
                for (size_t i {}; i < m_arcs.size(); ++i) all.nodes.push_back(i);
                Region best {findRegion(std::move(all))};
                if (best.nodes.empty()) return false;
                // A robot that can fulfil its goal alone is left out if the others can loop without it
                for (RobotSet candidates {best.progress & m_can_finish(best.nodes[0])}; candidates; candidates &= candidates - 1) {
                    Region smaller {findRegion({best.nodes, best.excluded | (candidates & -candidates), 0})};
                    if (!smaller.nodes.empty()) best = std::move(smaller);
                }
                start = best.nodes[0];
                const uint32_t label {++m_labels};
                for (const auto n: best.nodes) m_subset[n] = label;
                // Through an arc where each robot progresses, the nearest first, then back to the start
                size_t current {start};
                while (best.progress) {
                    const ProductArc *last {walk(current, label, best.excluded, transitions, [&best](const ProductArc &arc) {
                        return (arc.accepting & best.progress) != 0;
                    })};
                    best.progress &= ~last->accepting;
                    current = last->target;
                }
                if (current != start) walk(current, label, best.excluded, transitions, [start](const ProductArc &arc) { return arc.target == start; });
                return true;
            }

        private:
            struct Region {
                std::vector<size_t> nodes; // Sorted
                RobotSet excluded {};      // Robots that take no part
                RobotSet progress {};      // Robots that can progress in it
            };

            // Component of region where a loop is possible, with the node of smallest index; without nodes if there is none
            Region findRegion(Region region) {
                std::vector<Region> tasks;
                tasks.push_back(std::move(region));
                Region best;
                while (!tasks.empty()) {
                    const Region task {std::move(tasks.back())};
                    tasks.pop_back();
                    for (auto &component: components(task.nodes, task.excluded)) {
                        const size_t first {*std::min_element(component.begin(), component.end())};
                        if (!best.nodes.empty() && first >= best.nodes[0]) continue;
                        const uint32_t label {++m_labels};
                        for (const auto n: component) m_subset[n] = label;
                        RobotSet members {}, progress {};
                        for (const auto n: component) {
                            for (const auto &arc: m_arcs[n]) {
                                if (arc.members & task.excluded || m_subset[arc.target] != label) continue;
                                members |= arc.members;
                                progress |= arc.accepting;
                            }
                        }
                        if (!members) continue;
                        const RobotSet idle {m_all & ~progress};
                        if (members & idle) {
                            tasks.push_back({std::move(component), task.excluded | idle, 0});
                        } else if ((m_can_finish(first) & idle) == idle) { // Their local states are the same in the component
                            std::sort(component.begin(), component.end());
                            best = {std::move(component), task.excluded, progress};
                        }
                    }
                }
                return best;
            }

            // Appends the transitions of a shortest walk ending with an arc satisfying last, and returns this arc
            template<typename Last>
            const ProductArc *walk(const size_t from, const uint32_t label, const RobotSet excluded, std::vector<uint32_t> &transitions, Last last) {
                std::unordered_map<size_t, std::pair<size_t, const ProductArc *>> parents {{from, {from, nullptr}}};
                std::vector<size_t> queue {from};
                for (size_t i {}; i < queue.size(); ++i) {
                    for (const auto &arc: m_arcs[queue[i]]) {
                        if (arc.members & excluded || m_subset[arc.target] != label) continue;
                        if (last(arc)) {
                            std::vector<uint32_t> way {arc.transition};
                            for (size_t n {queue[i]}; parents[n].second; n = parents[n].first) way.push_back(parents[n].second->transition);
                            transitions.insert(transitions.end(), way.rbegin(), way.rend());
                            return &arc;
                        }
                        if (parents.try_emplace(arc.target, queue[i], &arc).second) queue.push_back(arc.target);
                    }
                }
                throw std::logic_error("loop not found");
            }

            // Strongly connected components of nodes, without the arcs of the excluded robots (iterative Tarjan)
            std::vector<std::vector<size_t>> components(const std::vector<size_t> &nodes, const RobotSet excluded) {
                const uint32_t label {++m_labels};
                for (const auto n: nodes) m_subset[n] = label;
                std::vector<std::vector<size_t>> result;
                std::unordered_map<size_t, std::pair<size_t, size_t>> info; // index, lowlink
                info.reserve(nodes.size());
                std::vector<size_t> stack;
                std::unordered_map<size_t, char> on_stack;
                std::vector<std::pair<size_t, size_t>> calls; // node, next arc
                const auto visit {[&](const size_t n) {
                    const size_t i {info.size()};
                    info[n] = {i, i};
                    stack.push_back(n);
                    on_stack[n] = 1;
                    calls.emplace_back(n, 0);
                }};
                for (const auto root: nodes) {
                    if (info.contains(root)) continue;
                    visit(root);
                    while (!calls.empty()) {
                        const size_t n {calls.back().first};
                        if (calls.back().second < m_arcs[n].size()) {
                            const auto &arc {m_arcs[n][calls.back().second++]};
                            if (arc.members & excluded || m_subset[arc.target] != label) continue;
                            if (!info.contains(arc.target)) visit(arc.target);
                            else if (on_stack[arc.target]) info[n].second = std::min(info[n].second, info[arc.target].first);
                            continue;
                        }
                        calls.pop_back();
                        if (!calls.empty()) {
                            auto &low {info[calls.back().first].second};
                            low = std::min(low, info[n].second);
                        }
                        if (info[n].first != info[n].second) continue;
                        auto &component {result.emplace_back()};
                        do {
                            component.push_back(stack.back());
                            on_stack[stack.back()] = 0;
                            stack.pop_back();
                        } while (component.back() != n);
                    }
                }
                return result;
            }

            const std::vector<std::vector<ProductArc>> &m_arcs;
            RobotSet m_all;
            std::function<RobotSet(size_t)> m_can_finish;
            std::vector<uint32_t> m_subset; // Label of the set of nodes being considered
            uint32_t m_labels {};
        };
    }

    SearchResult search(const SearchProblem &problem) {
        const size_t robots {problem.initial.size()};
        const auto start {std::chrono::steady_clock::now()};
        std::map<std::string, std::vector<size_t>> participants;
        for (size_t r {}; r < robots; ++r) {
            for (const auto &t: problem.syncs[r]) participants[t].push_back(r);
        }
        // Expansions received, with the firings sorted by transition
        struct Local {
            bool goal;
            std::map<std::string, std::vector<std::pair<uint32_t, bool>>> firings; // (target, accepting)
        };
        std::vector<std::unordered_map<uint32_t, Local>> known(robots);

        struct Node {
            const Product *product; // Key of index
            size_t parent;
            const std::string *via;
        };
        std::unordered_map<Product, size_t, ProductHash> index;
        std::vector<Node> nodes; // Also the queue
        const auto add {[&](const Product &p, const size_t parent, const std::string *via) {
            const auto [it, inserted] {index.try_emplace(p, nodes.size())};
            if (inserted) nodes.push_back({&it->first, parent, via});
            return it->second;
        }};
        add(problem.initial, 0, nullptr);
        if (problem.loops && robots > 64) throw std::invalid_argument("LTL goals: at most 64 robots are supported");
        std::vector<std::vector<ProductArc>> arcs; // Of the explored products, if loops are searched for
        std::vector<const std::string *> transitions;
        for (const auto &[t, members]: participants) transitions.push_back(&t);

        SearchResult result;
        const auto stop {[&](const std::string &reason) {
            result.status = SearchResult::Status::limit;
            result.message = reason;
            return result;
        }};
        const auto path_to {[&](const size_t node) {
            for (size_t i {node}; nodes[i].via; i = nodes[i].parent) result.syncs.push_back(*nodes[i].via);
            std::reverse(result.syncs.begin(), result.syncs.end());
            result.status = SearchResult::Status::found;
        }};
        // Searches for a loop in the explored products
        const auto find_loop {[&] {
            std::vector<std::vector<ProductArc>> explored(arcs.size());
            for (size_t i {}; i < arcs.size(); ++i) {
                for (const auto &arc: arcs[i]) if (arc.target < arcs.size()) explored[i].push_back(arc);
            }
            LoopFinder finder {explored, robots, [&](const size_t node) {
                RobotSet set {};
                for (size_t r {}; r < robots; ++r) if (known[r].at((*nodes[node].product)[r]).goal) set |= RobotSet {1} << r;
                return set;
            }};
            size_t first {};
            std::vector<uint32_t> loop;
            if (!finder.find(first, loop)) return false;
            path_to(first);
            for (const auto t: loop) result.loop.push_back(*transitions[t]);
            result.loop_states = *nodes[first].product;
            return true;
        }};
        // The local states of several products are requested together: less exchanges with the robots. The batches remain small
        // at the beginning (the goals may be close) and when the expansions are slow
        constexpr size_t max_batch {256};
        size_t batch {1}, requested {};
        const auto request {[&](const size_t current) {
            const size_t end {std::min(nodes.size(), current + batch)};
            std::vector<std::vector<uint32_t>> missing(robots);
            bool any {false};
            for (requested = std::max(requested, current); requested < end; ++requested) {
                const Product &product {*nodes[requested].product};
                for (size_t r {}; r < robots; ++r) {
                    if (!known[r].try_emplace(product[r]).second) continue;
                    missing[r].push_back(product[r]);
                    any = true;
                }
            }
            if (!any) return;
            const auto before {std::chrono::steady_clock::now()};
            const auto expansions {problem.expand(missing)};
            for (size_t r {}; r < robots; ++r) {
                if (expansions.at(r).size() != missing[r].size()) throw std::runtime_error("incomplete expansion");
                for (size_t i {}; i < missing[r].size(); ++i) {
                    Local &local {known[r][missing[r][i]]};
                    local.goal = expansions[r][i].goal;
                    for (const auto &f: expansions[r][i].firings) local.firings[f.transition].emplace_back(f.target, f.accepting);
                }
            }
            const bool slow {std::chrono::steady_clock::now() - before > std::chrono::milliseconds(200)};
            batch = slow ? std::max<size_t>(1, batch / 2) : std::min(max_batch, 2 * batch);
        }};
        size_t next_check {1};
        for (size_t current {}; current < nodes.size(); ++current) {
            // Each time the number of explored products has doubled: the total cost remains linear
            if (problem.loops && current == next_check) {
                if (find_loop()) return result;
                next_check *= 2;
            }
            result.explored = current + 1;
            if (problem.cancelled && problem.cancelled()) return stop("planning cancelled");
            if (std::chrono::steady_clock::now() - start > problem.timeout) return stop("planning timeout");
            if (nodes.size() > problem.max_states) return stop("too many global states");

            const Product &product {*nodes[current].product};
            if (current >= requested) request(current);

            std::vector<const Local *> locals;
            for (size_t r {}; r < robots; ++r) locals.push_back(&known[r].at(product[r]));
            if (std::all_of(locals.begin(), locals.end(), [](const Local *l) { return l->goal; })) {
                path_to(current);
                result.loop_states = product;
                return result;
            }
            if (problem.loops) arcs.emplace_back();

            uint32_t transition_index {};
            for (const auto &[transition, members]: participants) {
                const uint32_t id {transition_index++};
                // Enabled if every robot sharing the transition can fire it
                std::vector<const std::vector<std::pair<uint32_t, bool>> *> targets;
                for (const auto r: members) {
                    const auto it {locals[r]->firings.find(transition)};
                    if (it == locals[r]->firings.end()) break;
                    targets.push_back(&it->second);
                }
                if (targets.size() != members.size()) continue;
                // Every combination of the states they can reach
                std::vector<size_t> choice(members.size(), 0);
                Product next {product};
                for (bool more {true}; more;) {
                    ProductArc arc {0, id, 0, 0};
                    for (size_t i {}; i < members.size(); ++i) {
                        const auto &[target, accepting] {(*targets[i])[choice[i]]};
                        next[members[i]] = target;
                        if (!problem.loops) continue;
                        arc.members |= RobotSet {1} << members[i];
                        if (accepting) arc.accepting |= RobotSet {1} << members[i];
                    }
                    const size_t reached {add(next, current, &transition)};
                    if (problem.loops) {
                        arc.target = static_cast<uint32_t>(reached);
                        arcs[current].push_back(arc);
                    }
                    more = false;
                    for (size_t i {}; i < members.size() && !more; ++i) {
                        if (++choice[i] < targets[i]->size()) more = true;
                        else choice[i] = 0;
                    }
                }
            }
        }
        if (problem.loops && find_loop()) return result;
        result.message = "the goals are not reachable";
        return result;
    }

    Goal combineGoals(const std::vector<Goal> &goals) {
        Goal all {""};
        all.ltl = std::any_of(goals.begin(), goals.end(), [](const Goal &g) { return g.ltl; });
        for (const auto &goal: goals) {
            if (goal.text.find_first_not_of(" \t") == std::string::npos) continue;
            all.keep_moving = all.keep_moving || goal.keep_moving;
            // With an LTL goal, a final condition becomes a condition that holds forever from some point on
            all.text += (all.text.empty() ? "" : " && ") + std::string(all.ltl && !goal.ltl ? "F G (" : "(") + goal.text + ")";
        }
        return all;
    }

    std::vector<std::string> project(const std::vector<std::string> &syncs, const std::vector<std::string> &own) {
        std::vector<std::string> result;
        std::copy_if(syncs.begin(), syncs.end(), std::back_inserter(result), [&own](const std::string &t) {
            return std::find(own.begin(), own.end(), t) != own.end();
        });
        return result;
    }

    namespace {
        /*
         * Enters the loop as soon as possible: w a (u a)(u a)... is the same behaviour as w (a u)(a u)... A synchronisation
         * is moved into the loop by all its robots together.
         */
        void foldLoop(std::vector<std::string> &syncs, std::vector<std::string> &loop, std::vector<LocalPlan> &plans) {
            const auto fold {[](LocalPlan &plan) {
                plan.steps.pop_back();
                std::rotate(plan.loop.begin(), plan.loop.end() - 1, plan.loop.end());
            }};
            const auto foldable {[](const LocalPlan &plan) {
                return !plan.steps.empty() && !plan.loop.empty() && plan.steps.back().transition == plan.loop.back().transition;
            }};
            while (true) {
                for (auto &plan: plans) while (foldable(plan) && !plan.steps.back().sync) fold(plan);
                if (syncs.empty() || loop.empty() || syncs.back() != loop.back()) return;
                const std::string sync {syncs.back()};
                std::vector<LocalPlan *> members;
                for (auto &plan: plans) {
                    const auto is_sync {[&sync](const LocalStep &s) { return s.sync && s.transition == sync; }};
                    if (std::none_of(plan.loop.begin(), plan.loop.end(), is_sync)) continue;
                    if (!foldable(plan) || !is_sync(plan.steps.back())) return;
                    members.push_back(&plan);
                }
                for (auto *plan: members) fold(*plan);
                syncs.pop_back();
                std::rotate(loop.begin(), loop.end() - 1, loop.end());
            }
        }
    }

    Plan mergePlans(std::vector<std::string> syncs, std::vector<std::string> loop, std::vector<LocalPlan> local_plans) {
        foldLoop(syncs, loop, local_plans);
        constexpr size_t none {SIZE_MAX};
        const size_t robots {local_plans.size()};
        Plan plan;
        std::vector<size_t> last(robots, none);
        const auto merge {[&](const std::vector<std::string> &order, std::vector<LocalStep> LocalPlan::*part, const bool is_loop) {
            std::vector<size_t> position(robots, 0);
            const auto append {[&](const std::string &transition, const std::vector<size_t> &members, const double duration) {
                PlanStep step {transition, members, 0, duration, {}, is_loop};
                for (const auto r: members) {
                    if (last[r] == none) continue;
                    if (std::find(step.predecessors.begin(), step.predecessors.end(), last[r]) == step.predecessors.end()) {
                        step.predecessors.push_back(last[r]);
                    }
                    step.start = std::max(step.start, plan.steps[last[r]].start + plan.steps[last[r]].duration);
                }
                for (const auto r: members) last[r] = plan.steps.size();
                plan.makespan = std::max(plan.makespan, step.start + duration);
                plan.steps.push_back(std::move(step));
            }};
            // Local steps of robot r up to its next synchronisation
            const auto append_local {[&](const size_t r) {
                const auto &steps {local_plans[r].*part};
                for (; position[r] < steps.size() && !steps[position[r]].sync; ++position[r]) {
                    append(steps[position[r]].transition, {r}, steps[position[r]].duration);
                }
            }};
            for (size_t r {}; r < robots; ++r) append_local(r);
            for (const auto &sync: order) {
                std::vector<size_t> members;
                double duration {};
                for (size_t r {}; r < robots; ++r) {
                    const auto &steps {local_plans[r].*part};
                    if (position[r] < steps.size() && steps[position[r]].transition == sync) {
                        members.push_back(r);
                        duration = std::max(duration, steps[position[r]].duration);
                    }
                }
                if (members.empty()) throw std::logic_error("no local plan contains " + sync);
                append(sync, members, duration);
                for (const auto r: members) {
                    ++position[r];
                    append_local(r);
                }
            }
            for (size_t r {}; r < robots; ++r) {
                if (position[r] != (local_plans[r].*part).size()) throw std::logic_error("inconsistent local plans");
            }
        }};
        merge(syncs, &LocalPlan::steps, false);
        merge(loop, &LocalPlan::loop, true);

        // Period: schedule of more laps, until the waits between the robots are the same from a lap to the next one
        constexpr int laps {60};
        std::vector<double> free(robots, 0), middle;
        for (int lap {}; lap < 2 * laps; ++lap) {
            if (lap == laps) middle = free;
            for (const auto &step: plan.steps) {
                if (!step.loop) continue;
                double start {};
                for (const auto r: step.robots) start = std::max(start, free[r]);
                for (const auto r: step.robots) free[r] = start + step.duration;
            }
        }
        for (size_t r {}; r < robots; ++r) plan.period = std::max(plan.period, (free[r] - middle[r]) / laps);
        return plan;
    }

    SearchResult planMission(const std::vector<RobotModule *> &modules, const std::vector<Goal> &goals, Plan &plan,
                             const double optimization, bool *optimal, const std::vector<std::vector<std::string>> &forbidden,
                             const bool resume, const std::function<bool()> &cancelled) {
        SearchProblem problem;
        problem.cancelled = cancelled;
        for (size_t r {}; r < modules.size(); ++r) {
            problem.initial.push_back(modules[r]->prepare(goals.at(r), forbidden.empty() ? std::vector<std::string> {} : forbidden.at(r), resume));
            problem.syncs.push_back(modules[r]->syncTransitions());
            problem.loops = problem.loops || goals[r].ltl;
        }
        problem.expand = [&modules](const std::vector<std::vector<uint32_t>> &states) {
            std::vector<std::vector<Expansion>> result(states.size());
            for (size_t r {}; r < states.size(); ++r) {
                for (const auto s: states[r]) result[r].push_back(modules[r]->expand(s));
            }
            return result;
        };
        SearchResult result {search(problem)};
        if (result.status != SearchResult::Status::found) return result;
        std::vector<LocalPlan> local_plans(modules.size());
        for (size_t r {}; r < modules.size(); ++r) {
            if (!modules[r]->localPlan(project(result.syncs, problem.syncs[r]), project(result.loop, problem.syncs[r]),
                                       result.loop_states[r], local_plans[r])) throw std::logic_error("no local plan");
        }
        plan = mergePlans(result.syncs, result.loop, local_plans);
        if (optimization <= 0) return result;
        TimedProblem timed;
        timed.syncs = problem.syncs;
        timed.time_limit = optimization;
        timed.cancelled = cancelled;
        for (size_t r {}; r < modules.size(); ++r) {
            auto &durations {timed.durations.emplace_back()};
            for (const auto &t: problem.syncs[r]) durations.push_back(modules[r]->findTransition(t)->duration);
        }
        timed.expand = [&modules](const std::vector<std::vector<uint32_t>> &entries) {
            std::vector<std::vector<TimedExpansion>> expansions(entries.size());
            for (size_t r {}; r < entries.size(); ++r) {
                for (const auto e: entries[r]) expansions[r].push_back(modules[r]->expandTimed(e));
            }
            return expansions;
        };
        timed.local_plans = [&modules](const auto &choices, const auto &loop) {
            std::vector<LocalPlan> plans;
            for (size_t r {}; r < modules.size(); ++r) plans.push_back(modules[r]->timedPlan(choices[r], loop[r]));
            return plans;
        };
        const bool proven {improve(plan, timed)};
        if (optimal) *optimal = proven;
        return result;
    }
}
