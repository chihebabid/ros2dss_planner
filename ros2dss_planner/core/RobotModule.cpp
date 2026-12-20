#include <algorithm>
#include <fstream>
#include <limits>
#include <map>
#include <queue>
#include <stdexcept>
#include "RobotModule.h"
#include "dss/SCC.h"

namespace dss {
    namespace {
        // Words of a file; ',' ';' '(' ':' ')' are separators, '[' and ']' are words, '#' starts a comment
        class Words {
        public:
            explicit Words(std::istream &input) {
                std::string line;
                while (std::getline(input, line)) {
                    std::string word;
                    const auto flush {[&] {
                        if (!word.empty()) m_words.push_back(std::move(word));
                        word.clear();
                    }};
                    for (const char c: line) {
                        if (c == '#') break;
                        if (static_cast<unsigned char>(c) <= ' ' || std::string_view {",;(:)"}.find(c) != std::string_view::npos) flush();
                        else if (c == '[' || c == ']') {
                            flush();
                            m_words.emplace_back(1, c);
                        } else word += c;
                    }
                    flush();
                }
            }

            [[nodiscard]] bool atEnd() const { return m_pos >= m_words.size(); }

            const std::string &next() {
                if (atEnd()) throw std::runtime_error("Petri net: unexpected end of file");
                return m_words[m_pos++];
            }

            [[nodiscard]] bool nextIs(const std::string &word) const { return !atEnd() && m_words[m_pos] == word; }

            uint32_t number() {
                const std::string &text {next()};
                if (text.size() > 9 || text.find_first_not_of("0123456789") != std::string::npos) {
                    throw std::runtime_error("Petri net: number expected instead of '" + text + "'");
                }
                return static_cast<uint32_t>(std::stoul(text));
            }

        private:
            std::vector<std::string> m_words;
            size_t m_pos {};
        };
    }

    RobotModule RobotModule::parse(std::istream &input) {
        Words words {input};
        RobotModule module;
        std::vector<uint32_t> tokens;
        const auto transition {[&module](const std::string &name) -> Transition & {
            for (auto &t: module.m_transitions) if (t.name == name) return t;
            throw std::runtime_error("Petri net: unknown transition '" + name + "'");
        }};
        std::set<std::string> sections;
        while (!words.atEnd()) {
            const std::string section {words.next()};
            if (section == "Total" || section == "Module") { // The robots are identified by their names
                words.number();
                continue;
            }
            if (!sections.insert(section).second) throw std::runtime_error("Petri net: duplicate section " + section);
            if (section == "Places") {
                uint32_t marking {};
                while (!words.nextIs("End")) {
                    const std::string name {words.next()};
                    if (name == "Marquage") {
                        marking = words.number();
                    } else {
                        if (module.placeIndex(name) >= 0) throw std::runtime_error("Petri net: duplicate place '" + name + "'");
                        module.m_places.push_back(name);
                        tokens.push_back(marking);
                    }
                }
            } else if (section == "Transitions") {
                while (!words.nextIs("End")) {
                    Transition t;
                    t.name = words.next();
                    if (module.findTransition(t.name)) throw std::runtime_error("Petri net: duplicate transition '" + t.name + "'");
                    module.m_transitions.push_back(std::move(t));
                }
            } else if (section == "Input" || section == "Output") {
                while (!words.nextIs("End")) {
                    Transition &t {transition(words.next())};
                    if (words.next() != "[") throw std::runtime_error("Petri net: '[' expected after '" + t.name + "'");
                    std::map<size_t, uint32_t> weights;
                    while (!words.nextIs("]")) {
                        const std::string name {words.next()};
                        const int place {module.placeIndex(name)};
                        if (place < 0) throw std::runtime_error("Petri net: unknown place '" + name + "'");
                        uint32_t weight {1};
                        if (words.nextIs("-")) {
                            words.next();
                            weight = words.number();
                        }
                        weights[static_cast<size_t>(place)] += weight;
                    }
                    words.next();
                    (section == "Input" ? t.inputs : t.outputs).assign(weights.begin(), weights.end());
                }
            } else if (section == "Sync") {
                while (!words.nextIs("End")) transition(words.next()).sync = true;
            } else {
                throw std::runtime_error("Petri net: unknown section '" + section + "'");
            }
            words.next(); // End
        }
        if (module.m_places.empty()) throw std::runtime_error("Petri net: no place");
        module.m_marking = Marking(module.m_places.size());
        for (size_t i {}; i < tokens.size(); ++i) module.m_marking.setTokens(i, tokens[i]);
        return module;
    }

    RobotModule RobotModule::load(const std::string &file_name) {
        std::ifstream file {file_name};
        if (!file) throw std::runtime_error("cannot open " + file_name);
        try {
            return parse(file);
        } catch (const std::exception &e) {
            throw std::runtime_error(file_name + ": " + e.what());
        }
    }

    std::vector<std::string> RobotModule::syncTransitions() const {
        std::vector<std::string> result;
        for (const auto &t: m_transitions) if (t.sync) result.push_back(t.name);
        return result;
    }

    int RobotModule::placeIndex(const std::string &name) const {
        const auto it {std::find(m_places.begin(), m_places.end(), name)};
        return it == m_places.end() ? -1 : static_cast<int>(it - m_places.begin());
    }

    const Transition *RobotModule::findTransition(const std::string &name) const {
        for (const auto &t: m_transitions) if (t.name == name) return &t;
        return nullptr;
    }

    void RobotModule::setDuration(const std::string &transition, const double duration) {
        if (!(duration >= 0)) throw std::invalid_argument("negative duration of '" + transition + "'");
        for (auto &t: m_transitions) {
            if (t.name == transition) {
                t.duration = duration;
                return;
            }
        }
        throw std::invalid_argument("unknown transition '" + transition + "'");
    }

    bool RobotModule::enabled(const Transition &t, const Marking &m) {
        return std::all_of(t.inputs.begin(), t.inputs.end(), [&m](const auto &i) { return m.getTokens(i.first) >= i.second; });
    }

    Marking RobotModule::successor(const Transition &t, const Marking &m) const {
        Marking result {m};
        for (const auto &[place, weight]: t.inputs) result.setTokens(place, result.getTokens(place) - weight);
        for (const auto &[place, weight]: t.outputs) {
            const uint32_t tokens {result.getTokens(place) + weight};
            if (tokens > std::numeric_limits<Marking::token_t>::max()) {
                throw std::runtime_error("more than 255 tokens in place '" + m_places[place] + "': the net must be bounded");
            }
            result.setTokens(place, tokens);
        }
        return result;
    }

    bool RobotModule::canFire(const std::string &transition) const {
        const Transition *t {findTransition(transition)};
        return t && enabled(*t, m_marking);
    }

    bool RobotModule::fire(const std::string &transition) {
        if (!canFire(transition)) return false;
        if (m_prepared) { // What the goal has seen so far
            const auto letter {m_goal_automaton.letter(m_marking, transition)};
            std::set<uint32_t> next;
            for (const auto q: m_progress) for (const auto target: m_goal_automaton.successors(q, letter)) next.insert(target);
            m_progress.assign(next.begin(), next.end());
        }
        m_marking = successor(*findTransition(transition), m_marking);
        return true;
    }

    uint32_t RobotModule::prepare(const Goal &goal, const std::vector<std::string> &forbidden, const bool resume) {
        constexpr size_t max_automaton {std::numeric_limits<Marking::token_t>::max() - 1}; // One may be added to resume
        if (resume && !m_prepared) throw std::logic_error("no search to resume");
        if (!resume) {
            m_prepared = false;
            Condition final;
            Automaton automaton;
            if (goal.ltl) {
                automaton = translateLtl(goal.text, m_places, [this] {
                    std::vector<std::string> names;
                    for (const auto &t: m_transitions) names.push_back(t.name);
                    return names;
                }());
                if (automaton.edges.size() > max_automaton) {
                    throw std::invalid_argument("formula '" + goal.text + "': automaton of more than " + std::to_string(max_automaton) + " states");
                }
            } else {
                if (goal.keep_moving) throw std::invalid_argument("a robot cannot both reach a final condition and keep moving");
                final = parseCondition(goal.text, [this](const std::string &name) { return placeIndex(name); });
                // Without goal, it may also help the others forever
                automaton = Automaton::trivial(goal.text.find_first_not_of(" \t") == std::string::npos);
            }
            m_goal = goal;
            m_final = std::move(final);
            m_goal_automaton = std::move(automaton);
            m_progress = {m_goal_automaton.initial};
            m_prepared = true;
        }
        m_states.clear(); // Before the graphs: its keys belong to them
        m_graphs.clear();
        m_forbidden = {forbidden.begin(), forbidden.end()};
        m_automaton = m_goal_automaton.startingFrom(m_progress);
        m_start = Marking(m_places.size() + 1);
        for (size_t i {}; i < m_places.size(); ++i) m_start.setTokens(i, m_marking.getTokens(i));
        m_start.setTokens(m_places.size(), m_automaton.initial);
        m_entries.clear();
        m_entry_index.clear();
        m_local_loops.clear();
        entryOf(m_start);
        return stateOf(m_start);
    }

    bool RobotModule::canStop(const Marking &m) const {
        if (!m_goal.ltl) return m_final(m);
        return !m_goal.keep_moving && m_automaton.acceptsForever(automatonState(m), m_automaton.letter(m, ""));
    }

    std::vector<Marking> RobotModule::moves(const Transition &t, const Marking &m) const {
        std::vector<Marking> result;
        const Marking reached {successor(t, m)};
        for (const auto q: m_automaton.successors(automatonState(m), m_automaton.letter(m, t.name))) {
            result.push_back(reached);
            result.back().setTokens(m_places.size(), q);
        }
        return result;
    }

    uint32_t RobotModule::stateOf(const Marking &marking) {
        if (const auto it {m_states.find(&marking)}; it != m_states.end()) return it->second;
        m_graphs.push_back(explore(marking));
        const auto state {static_cast<uint32_t>(m_graphs.size() - 1)};
        for (const Marking *m: *m_graphs.back()->getInitialSCC()->getListStates()) m_states.emplace(m, state);
        return state;
    }

    std::unique_ptr<LocalGraph> RobotModule::explore(const Marking &marking) {
        auto graph {std::make_unique<LocalGraph>()};
        graph->insertMarking(new Marking(marking));
        // The list of the markings is also the queue of those to explore
        for (size_t i {}; i < graph->getListMarkings().size(); ++i) {
            Marking *current {graph->getListMarkings()[i]};
            for (auto &t: m_transitions) {
                if (t.sync || !allowed(t) || !enabled(t, *current)) continue;
                for (const auto &reached: moves(t, *current)) {
                    Marking *target {graph->existMarking(&reached)};
                    if (!target) {
                        if (graph->getListMarkings().size() >= m_max_markings) {
                            throw std::runtime_error("more than " + std::to_string(m_max_markings) + " markings in a local graph");
                        }
                        target = new Marking(reached);
                        graph->insertMarking(target);
                    }
                    current->addSucc(&t, target);
                }
            }
        }
        graph->computeSCCTarjan();
        return graph;
    }

    Expansion RobotModule::expand(const uint32_t state) {
        if (state >= m_graphs.size()) throw std::invalid_argument("unknown local state " + std::to_string(state));
        const LocalGraph *graph {m_graphs[state].get()}; // stateOf() may move m_graphs
        const auto &markings {graph->getListMarkings()};
        // Markings that can be reached after entering an accepting state of the automaton
        std::vector<char> accepted(markings.size(), 0);
        std::vector<const Marking *> stack;
        const auto accept {[&](const Marking *m) {
            if (accepted[m->getPosition()]) return;
            accepted[m->getPosition()] = 1;
            stack.push_back(m);
        }};
        Expansion result;
        for (const Marking *m: markings) {
            for (const auto &[t, target]: m->getListSucc()) {
                if (!isAccepting(*target)) continue;
                accept(target);
                // A local cycle through an accepting state: it can be repeated forever
                result.goal = result.goal || target->getSCCContainer() == m->getSCCContainer();
            }
            result.goal = result.goal || canStop(*m);
        }
        while (!stack.empty()) {
            const Marking *m {stack.back()};
            stack.pop_back();
            for (const auto &[t, target]: m->getListSucc()) accept(target);
        }
        std::map<std::pair<std::string, uint32_t>, bool> firings;
        for (const Marking *m: markings) {
            for (const auto &t: m_transitions) {
                if (!t.sync || !allowed(t) || !enabled(t, *m)) continue;
                for (const auto &reached: moves(t, *m)) {
                    bool &accepting {firings[{t.name, stateOf(reached)}]};
                    accepting = accepting || accepted[m->getPosition()] || isAccepting(reached);
                }
            }
        }
        for (const auto &[firing, accepting]: firings) result.firings.push_back({firing.first, firing.second, accepting});
        return result;
    }

    /*
     * Dijkstra on (number of synchronisations fired, marking, accepting state entered since the start). The order of the
     * synchronisations is fixed, so each robot computes its part independently: any interleaving respecting this order is
     * an execution of the whole system.
     */
    class RobotModule::ShortestPaths {
    public:
        struct Node {
            Marking marking;
            size_t level;
            bool accepted;
            std::pair<double, uint32_t> cost; // Duration, then number of transitions
            size_t parent;
            const Transition *via;
            bool done {false};
        };

        // Visits the nodes in the order of their costs, until visit(index of the node) returns true
        template<typename Visit>
        ShortestPaths(const RobotModule &module, const Marking &start, const std::vector<const Transition *> &syncs, Visit visit)
            : m_index(2 * (syncs.size() + 1)), m_max(module.m_max_markings) {
            reach(start, 0, false, {0, 0}, 0, nullptr);
            while (!m_queue.empty()) {
                const size_t current {m_queue.top().second};
                m_queue.pop();
                if (m_nodes[current].done) continue;
                m_nodes[current].done = true;
                if (visit(m_nodes, current)) return;
                const Node node {m_nodes[current]}; // m_nodes grows below
                for (const auto &t: module.m_transitions) {
                    if (t.sync ? node.level == syncs.size() || syncs[node.level] != &t : !module.allowed(t)) continue;
                    if (!enabled(t, node.marking)) continue;
                    for (const auto &reached: module.moves(t, node.marking)) {
                        reach(reached, node.level + t.sync, node.accepted || module.isAccepting(reached),
                              {node.cost.first + t.duration, node.cost.second + 1}, current, &t);
                    }
                }
            }
        }

        // Nodes of the path to node, the start included
        [[nodiscard]] std::vector<size_t> path(size_t node) const {
            std::vector<size_t> result {node};
            for (; m_nodes[node].via; result.push_back(node)) node = m_nodes[node].parent;
            std::reverse(result.begin(), result.end());
            return result;
        }

        [[nodiscard]] std::vector<LocalStep> steps(const size_t node) const {
            std::vector<LocalStep> result;
            for (const auto i: path(node)) {
                if (const auto *t {m_nodes[i].via}; t) result.push_back({t->name, t->duration, t->sync});
            }
            return result;
        }

        [[nodiscard]] const Node &operator[](const size_t node) const { return m_nodes[node]; }

    private:
        using Cost = std::pair<double, uint32_t>;

        void reach(const Marking &marking, const size_t level, const bool accepted, const Cost &cost, const size_t parent,
                   const Transition *via) {
            const auto [it, inserted] {m_index[2 * level + accepted].try_emplace(marking, m_nodes.size())};
            if (inserted) {
                if (m_nodes.size() >= m_max) throw std::runtime_error("more than " + std::to_string(m_max) + " markings in a local plan");
                m_nodes.push_back({marking, level, accepted, cost, parent, via});
            } else {
                Node &node {m_nodes[it->second]};
                if (node.done || node.cost <= cost) return;
                node.cost = cost;
                node.parent = parent;
                node.via = via;
            }
            m_queue.emplace(cost, it->second);
        }

        struct Hash {
            size_t operator()(const Marking &m) const { return m.hash(); }
        };
        std::vector<Node> m_nodes;
        std::vector<std::unordered_map<Marking, size_t, Hash>> m_index; // Per level and accepted
        std::priority_queue<std::pair<Cost, size_t>, std::vector<std::pair<Cost, size_t>>, std::greater<>> m_queue;
        size_t m_max;
    };

    std::vector<const Transition *> RobotModule::sequenceOf(const std::vector<std::string> &syncs) const {
        std::vector<const Transition *> result;
        for (const auto &name: syncs) {
            const Transition *t {findTransition(name)};
            if (!t || !t->sync || !allowed(*t)) throw std::invalid_argument("'" + name + "' is not a synchronisation of the robot");
            result.push_back(t);
        }
        return result;
    }

    std::optional<RobotModule::Loop> RobotModule::loopFrom(const Marking &marking, const std::vector<const Transition *> &syncs) const {
        std::optional<size_t> found;
        const ShortestPaths paths {*this, marking, syncs, [&](const std::vector<ShortestPaths::Node> &nodes, const size_t i) {
            if (nodes[i].level != syncs.size() || !nodes[i].accepted || !(nodes[i].marking == marking)) return false;
            found = i;
            return true;
        }};
        if (!found) return std::nullopt;
        Loop loop {paths.steps(*found), {}, paths[*found].cost};
        for (const auto i: paths.path(*found)) loop.markings.push_back(paths[i].marking);
        loop.markings.pop_back(); // The same as the first one
        return loop;
    }

    bool RobotModule::localPlan(const std::vector<std::string> &syncs, const std::vector<std::string> &loop_syncs,
                                const uint32_t loop_state, LocalPlan &plan) const {
        if (m_graphs.empty()) throw std::logic_error("no search is prepared");
        constexpr size_t none {std::numeric_limits<size_t>::max()};
        const auto before {sequenceOf(syncs)}, during {sequenceOf(loop_syncs)};
        using Nodes = std::vector<ShortestPaths::Node>;
        plan = {};

        const auto loop_from {[&](const Marking &marking, Loop &loop) {
            auto found {loopFrom(marking, during)};
            if (found) loop = std::move(*found);
            return found.has_value();
        }};

        if (!during.empty()) {
            const auto steps_to {[&](const std::function<bool(const Marking &)> &target, Marking &reached) {
                size_t found {none};
                const ShortestPaths paths {*this, m_start, before, [&](const Nodes &nodes, const size_t i) {
                    if (nodes[i].level != before.size() || !target(nodes[i].marking)) return false;
                    found = i;
                    return true;
                }};
                if (found == none) return false;
                reached = paths[found].marking;
                plan.steps = paths.steps(found);
                return true;
            }};
            const auto in_loop_state {[&](const Marking &m) {
                const auto it {m_states.find(&m)};
                return it != m_states.end() && it->second == loop_state;
            }};
            Marking anchor;
            Loop loop;
            if (!steps_to(in_loop_state, anchor) || !loop_from(anchor, loop)) return false;
            // The loop comes back to the anchor, which may be a detour: try to close it right after its last synchronisation
            size_t last {loop.steps.size() - 1};
            while (!loop.steps[last].sync) --last;
            if (last + 1 < loop.steps.size()) {
                const Marking other {loop.markings[last + 1]};
                Loop shorter;
                Marking reached;
                if (in_loop_state(other) && loop_from(other, shorter) && shorter.cost < loop.cost
                    && steps_to([&other](const Marking &m) { return m == other; }, reached)) loop = std::move(shorter);
            }
            plan.loop = std::move(loop.steps);
            return true;
        }

        // Stop as soon as possible
        size_t stop {none};
        std::vector<size_t> candidates; // Accepting markings
        const ShortestPaths paths {*this, m_start, before, [&](const Nodes &nodes, const size_t i) {
            if (nodes[i].level != before.size()) return false;
            if (canStop(nodes[i].marking)) {
                stop = i;
                return true;
            }
            if (isAccepting(nodes[i].marking)) candidates.push_back(i);
            return false;
        }};
        if (stop != none) {
            plan.steps = paths.steps(stop);
            return true;
        }
        // Otherwise, the shortest local loop among those of the nearest accepting markings
        constexpr size_t max_candidates {100};
        size_t best {none};
        Loop best_loop;
        for (size_t i {}; i < candidates.size() && (i < max_candidates || best == none); ++i) {
            Loop loop;
            if (loop_from(paths[candidates[i]].marking, loop) && (best == none || loop.cost < best_loop.cost)) {
                best = candidates[i];
                best_loop = std::move(loop);
            }
        }
        if (best == none) return false;
        // Enter the loop at its first marking on the way
        const auto way {paths.path(best)};
        for (size_t i {}; i < way.size(); ++i) {
            if (paths[way[i]].level != before.size()) continue;
            const auto entry {std::find(best_loop.markings.begin(), best_loop.markings.end(), paths[way[i]].marking)};
            if (entry == best_loop.markings.end()) continue;
            plan.steps = paths.steps(way[i]);
            std::rotate(best_loop.steps.begin(), best_loop.steps.begin() + (entry - best_loop.markings.begin()), best_loop.steps.end());
            break;
        }
        plan.loop = std::move(best_loop.steps);
        return true;
    }

    // ---- Timed view

    uint32_t RobotModule::entryOf(const Marking &marking) {
        const auto [it, inserted] {m_entry_index.try_emplace(marking, static_cast<uint32_t>(m_entries.size()))};
        if (inserted) m_entries.push_back(marking);
        return it->second;
    }

    RobotModule::Alone RobotModule::loopAlone(const Marking &entry) const {
        constexpr size_t max_candidates {500};
        Alone result;
        std::unordered_map<Marking, size_t, MarkingHash> nearest; // Node of each marking
        std::vector<size_t> candidates;
        const ShortestPaths paths {*this, entry, {}, [&](const std::vector<ShortestPaths::Node> &nodes, const size_t i) {
            if (nearest.emplace(nodes[i].marking, i).second && isAccepting(nodes[i].marking)) candidates.push_back(i);
            return false;
        }};
        size_t tried {};
        for (const auto i: candidates) {
            if (tried++ == max_candidates) {
                result.exact = false;
                break;
            }
            const Marking &marking {paths[i].marking};
            auto it {m_local_loops.find(marking)};
            if (it == m_local_loops.end()) it = m_local_loops.emplace(marking, loopFrom(marking, {})).first;
            if (!it->second) continue;
            const Loop &loop {*it->second};
            // Entered at its nearest marking
            size_t first {};
            for (size_t k {1}; k < loop.markings.size(); ++k) {
                if (paths[nearest.at(loop.markings[k])].cost < paths[nearest.at(loop.markings[first])].cost) first = k;
            }
            const size_t node {nearest.at(loop.markings[first])};
            const double delay {paths[node].cost.first};
            if (result.loop && std::pair {result.loop->cost.first, result.delay} <= std::pair {loop.cost.first, delay}) continue;
            result.loop = loop;
            const auto shift {static_cast<std::ptrdiff_t>(first)};
            std::rotate(result.loop->steps.begin(), result.loop->steps.begin() + shift, result.loop->steps.end());
            std::rotate(result.loop->markings.begin(), result.loop->markings.begin() + shift, result.loop->markings.end());
            result.steps = paths.steps(node);
            result.delay = delay;
        }
        return result;
    }

    TimedExpansion RobotModule::expandTimed(const uint32_t entry) {
        if (entry >= m_entries.size()) throw std::invalid_argument("unknown entry " + std::to_string(entry));
        const Marking start {m_entries[entry]};
        TimedExpansion result;
        std::map<std::pair<const Transition *, uint32_t>, std::pair<double, double>> firings;
        const ShortestPaths paths {*this, start, {}, [&](const std::vector<ShortestPaths::Node> &nodes, const size_t i) {
            const auto &node {nodes[i]};
            const double cost {node.cost.first};
            if (result.stop == never && canStop(node.marking)) result.stop = cost;
            for (const auto &t: m_transitions) {
                if (!t.sync || !allowed(t) || !enabled(t, node.marking)) continue;
                for (const auto &reached: moves(t, node.marking)) {
                    auto &delays {firings.try_emplace({&t, entryOf(reached)}, never, never).first->second};
                    delays.first = std::min(delays.first, cost);
                    if (node.accepted || isAccepting(reached)) delays.second = std::min(delays.second, cost);
                }
            }
            return false;
        }};
        for (const auto &[firing, delays]: firings) {
            result.firings.push_back({firing.first->name, firing.second, delays.first, delays.second});
        }
        if (result.stop == never) {
            const Alone alone {loopAlone(start)};
            result.exact = alone.exact;
            if (alone.loop) {
                result.loop_delay = alone.delay;
                result.loop_period = alone.loop->cost.first;
            }
        }
        return result;
    }

    LocalPlan RobotModule::timedPlan(const std::vector<TimedChoice> &choices, const std::vector<TimedChoice> &loop) const {
        LocalPlan plan;
        uint32_t current {};
        const auto follow {[&](const TimedChoice &choice, std::vector<LocalStep> &steps) {
            const Transition &t {*sequenceOf({choice.transition})[0]};
            const Marking &target {m_entries.at(choice.target)};
            std::optional<size_t> found;
            const ShortestPaths paths {*this, m_entries[current], {}, [&](const std::vector<ShortestPaths::Node> &nodes, const size_t i) {
                if (!enabled(t, nodes[i].marking)) return false;
                if (choice.accepting && !nodes[i].accepted && !isAccepting(target)) return false;
                const auto reached {moves(t, nodes[i].marking)};
                if (std::find(reached.begin(), reached.end(), target) == reached.end()) return false;
                found = i;
                return true;
            }};
            if (!found) throw std::invalid_argument("'" + choice.transition + "' cannot be fired as planned");
            for (auto &step: paths.steps(*found)) steps.push_back(std::move(step));
            steps.push_back({t.name, t.duration, true});
            current = choice.target;
        }};
        for (const auto &choice: choices) follow(choice, plan.steps);
        if (!loop.empty()) {
            const uint32_t anchor {current};
            for (const auto &choice: loop) follow(choice, plan.loop);
            if (current != anchor) throw std::invalid_argument("the loop does not come back to its beginning");
            return plan;
        }
        std::optional<size_t> stop;
        const ShortestPaths paths {*this, m_entries[current], {}, [&](const std::vector<ShortestPaths::Node> &nodes, const size_t i) {
            if (!canStop(nodes[i].marking)) return false;
            stop = i;
            return true;
        }};
        if (stop) {
            for (auto &step: paths.steps(*stop)) plan.steps.push_back(std::move(step));
            return plan;
        }
        Alone alone {loopAlone(m_entries[current])};
        if (!alone.loop) throw std::invalid_argument("the robot cannot fulfil its goal alone");
        plan.steps.insert(plan.steps.end(), alone.steps.begin(), alone.steps.end());
        plan.loop = std::move(alone.loop->steps);
        return plan;
    }
}
