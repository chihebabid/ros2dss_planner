#include <array>
#include <deque>
#include <map>
#include <random>
#include <sstream>
#include <gtest/gtest.h>
#include "Planner.h"

using namespace dss;

namespace {
    RobotModule parse(const std::string &text) {
        std::istringstream in {text};
        return RobotModule::parse(in);
    }

    const std::string giver {
        "Total : 2 Module : 1 Places Marquage : 1; a, full Marquage : 0; b, c End Transitions go, far, give End "
        "Input go [ a ] far [ a ] give [ b full ] End Output go [ b ] far [ c ] give [ b ] End Sync give End"};
    const std::string taker {
        "Total : 2 Module : 2 Places Marquage : 1; x Marquage : 0; y, z End Transitions go, give End "
        "Input go [ x ] give [ y ] End Output go [ y ] give [ z ] End Sync give End"};

    using Joint = std::vector<std::vector<unsigned>>;

    Joint key(const std::vector<Marking> &ms) {
        Joint result;
        for (const auto &m: ms) {
            auto &tokens {result.emplace_back()};
            for (size_t i {}; i < m.getPlaceCount(); ++i) tokens.push_back(m.getTokens(i));
        }
        return result;
    }

    // Minimal number of synchronisations to the goals on the full product of the markings (0-1 BFS), -1: unreachable
    int bruteForce(std::vector<RobotModule> modules, const std::vector<std::string> &goals) {
        const size_t n {modules.size()};
        std::vector<Condition> conditions;
        std::vector<Marking> start;
        std::map<std::string, std::vector<size_t>> members;
        for (size_t r {}; r < n; ++r) {
            conditions.push_back(parseCondition(goals[r], [&](const std::string &p) { return modules[r].placeIndex(p); }));
            start.push_back(modules[r].marking());
            for (const auto &t: modules[r].syncTransitions()) members[t].push_back(r);
        }
        std::deque<std::pair<std::vector<Marking>, int>> queue {{start, 0}};
        std::set<Joint> done;
        while (!queue.empty()) {
            const auto [state, cost] {queue.front()};
            queue.pop_front();
            if (!done.insert(key(state)).second) continue;
            bool goal {true};
            for (size_t r {}; r < n; ++r) goal = goal && conditions[r](state[r]);
            if (goal) return cost;
            for (size_t r {}; r < n; ++r) {
                for (const auto &t: modules[r].transitions()) {
                    modules[r].setMarking(state[r]);
                    if (t.sync || !modules[r].fire(t.name)) continue;
                    auto next {state};
                    next[r] = modules[r].marking();
                    queue.emplace_front(next, cost);
                }
            }
            for (const auto &[t, list]: members) {
                auto next {state};
                bool ok {true};
                for (const auto r: list) {
                    modules[r].setMarking(state[r]);
                    ok = ok && modules[r].fire(t);
                    next[r] = modules[r].marking();
                }
                if (ok) queue.emplace_back(next, cost + 1);
            }
        }
        return -1;
    }

    // Tokens moving on a random graph, with some transitions shared by the robots
    RobotModule randomModule(std::mt19937 &rng, const int places, const int locals, const std::vector<std::string> &syncs,
                             const bool weights = true) {
        const auto pick {[&](const int k) { return static_cast<int>(rng() % static_cast<unsigned>(k)); }};
        std::ostringstream text, names, in, out, sync;
        text << "Places Marquage : " << 1 + pick(2) << "; p0 Marquage : 0;";
        for (int i {1}; i < places; ++i) text << " p" << i;
        const auto add {[&](const std::string &t) {
            names << " " << t;
            in << " " << t << " [ p" << pick(places) << " - " << (weights && pick(5) == 0 ? 2 : 1) << " ]";
            out << " " << t << " [ p" << pick(places) << " ]";
        }};
        for (int i {}; i < locals; ++i) add("t" + std::to_string(i));
        for (const auto &s: syncs) {
            if (pick(4) == 0) continue;
            add(s);
            sync << " " << s;
        }
        text << " End Transitions" << names.str() << " End Input" << in.str() << " End Output" << out.str() << " End Sync"
             << sync.str() << " End";
        return parse(text.str());
    }
    // A module holds its search, so it is not copyable
    RobotModule clone(const RobotModule &m) {
        std::ostringstream text;
        text << "Places";
        for (size_t p {}; p < m.places().size(); ++p) text << " Marquage " << unsigned {m.marking().getTokens(p)} << " " << m.places()[p];
        text << " End Transitions";
        for (const auto &t: m.transitions()) text << " " << t.name;
        for (const bool input: {true, false}) {
            text << (input ? " End Input" : " End Output");
            for (const auto &t: m.transitions()) {
                text << " " << t.name << " [";
                for (const auto &[p, w]: input ? t.inputs : t.outputs) text << " " << m.places()[p] << " - " << w;
                text << " ]";
            }
        }
        text << " End Sync";
        for (const auto &t: m.syncTransitions()) text << " " << t;
        text << " End";
        return parse(text.str());
    }
}

TEST(Parser, RejectsMalformedNets) {
    EXPECT_THROW(parse("Places Marquage : 1; a"), std::runtime_error);
    EXPECT_THROW(parse("Places Marquage : 1; a End Transitions t End Input t [ a End"), std::runtime_error);
    EXPECT_THROW(parse("Places Marquage : 1; a End Transitions t End Input t [ b ] End"), std::runtime_error);
    EXPECT_THROW(parse("Places Marquage : 1; a End Sync t End"), std::runtime_error);
    EXPECT_THROW(parse(""), std::runtime_error);
}

TEST(Parser, Weights) {
    auto m {parse("Places Marquage : 3; a Marquage : 0; b End Transitions t End Input t [ a - 2 ] End Output t [ b - 5 ] End Sync End")};
    EXPECT_TRUE(m.fire("t"));
    EXPECT_EQ(m.marking().getTokens(0), 1);
    EXPECT_EQ(m.marking().getTokens(1), 5);
    EXPECT_FALSE(m.fire("t"));
}

TEST(Condition, Syntax) {
    const auto index {[](const std::string &n) { return n == "a" ? 0 : n == "b" ? 1 : -1; }};
    Marking m {2};
    m.setTokens(0, 2);
    const auto eval {[&](const std::string &text) { return parseCondition(text, index)(m); }};
    EXPECT_TRUE(eval(""));
    EXPECT_TRUE(eval("a"));
    EXPECT_TRUE(eval("a==2 && !b"));
    EXPECT_TRUE(eval("b || (a > 1 && b <= 0)"));
    EXPECT_FALSE(eval("a != 2 || b >= 1"));
    EXPECT_TRUE(eval("a || b && b")); // && binds tighter
    for (const auto *bad: {"c", "a &&", "a >=", "(a", "a b", "a = 2", "a >= -1"}) EXPECT_THROW(eval(bad), std::invalid_argument) << bad;
}

TEST(Planner, Handover) {
    auto g {parse(giver)}, t {parse(taker)};
    g.setDuration("go", 4);
    Plan plan;
    const auto result {planMission({&g, &t}, {"", "z"}, plan)};
    ASSERT_EQ(result.status, SearchResult::Status::found);
    ASSERT_EQ(plan.steps.size(), 3u);
    EXPECT_EQ(plan.steps[2].transition, "give");
    EXPECT_EQ(plan.steps[2].robots, (std::vector<size_t> {0, 1}));
    EXPECT_EQ(plan.steps[2].predecessors, (std::vector<size_t> {0, 1}));
    EXPECT_DOUBLE_EQ(plan.steps[2].start, 4);
    EXPECT_DOUBLE_EQ(plan.makespan, 5);
    // The giver has left for c: the taker cannot be served
    EXPECT_EQ(planMission({&g, &t}, {"c", "z"}, plan).status, SearchResult::Status::unreachable);
}

TEST(Planner, ForbiddenTransition) {
    auto t {parse(taker)};
    t.prepare("z", {"go"});
    EXPECT_TRUE(t.expand(0).firings.empty());
    t.prepare("y", {"go"});
    EXPECT_FALSE(t.expand(0).goal);
}

TEST(Planner, UnboundedNetIsRejected) {
    auto m {parse("Places Marquage : 1; a Marquage : 0; b End Transitions t End Input t [ a ] End Output t [ a b ] End Sync End")};
    EXPECT_THROW(m.prepare("b"), std::exception);
}

TEST(Planner, RandomNetsAgreeWithFullProduct) {
    std::mt19937 rng {42};
    int found {}, unreachable {}, with_sync {};
    for (int round {}; round < 8000; ++round) {
        const size_t n {2 + rng() % 2};
        std::vector<RobotModule> modules;
        std::vector<std::string> goals;
        for (size_t r {}; r < n; ++r) {
            modules.push_back(randomModule(rng, 4, 3, {"s0", "s1", "s2"}));
            goals.push_back("p" + std::to_string(rng() % 4));
        }
        std::vector<RobotModule *> pointers;
        std::vector<RobotModule> copies;
        copies.reserve(n);
        for (size_t r {}; r < n; ++r) {
            copies.push_back(clone(modules[r]));
            pointers.push_back(&modules[r]);
        }
        const int expected {bruteForce(std::move(copies), goals)};
        Plan plan;
        const auto result {planMission(pointers, {goals.begin(), goals.end()}, plan)};
        if (expected < 0) {
            ++unreachable;
            ASSERT_EQ(result.status, SearchResult::Status::unreachable) << "round " << round;
            continue;
        }
        ++found;
        with_sync += expected > 0;
        ASSERT_EQ(result.status, SearchResult::Status::found) << "round " << round;
        ASSERT_EQ(result.syncs.size(), static_cast<size_t>(expected)) << "round " << round;
        // The plan is an execution, and it reaches the goals
        for (const auto &step: plan.steps) {
            std::vector<size_t> owners;
            for (size_t r {}; r < n; ++r) {
                const Transition *t {modules[r].findTransition(step.transition)};
                if (t && t->sync) owners.push_back(r);
            }
            if (owners.empty()) ASSERT_EQ(step.robots.size(), 1u);
            else ASSERT_EQ(step.robots, owners);
            for (const auto r: step.robots) ASSERT_TRUE(modules[r].fire(step.transition)) << "round " << round;
        }
        for (size_t r {}; r < n; ++r) {
            ASSERT_TRUE(parseCondition(goals[r], [&](const std::string &p) { return modules[r].placeIndex(p); })(modules[r].marking()));
        }
    }
    // The comparison is only meaningful if all the cases occur
    EXPECT_GT(found, 100);
    EXPECT_GT(unreachable, 100);
    EXPECT_GT(with_sync, 100);
    RecordProperty("with_sync", with_sync);
}

#ifdef DSS_WITH_SPOT
#include <spot/tl/parse.hh>

namespace {
    // Behaviour of a robot: letters, from the index loop repeated forever
    struct Word {
        std::vector<std::pair<Marking, std::string>> letters;
        size_t loop {};
    };

    // Direct evaluation of a formula at every position of a word, independently of the automata
    std::vector<char> evaluate(const spot::formula &f, const Word &w, const RobotModule &m) {
        const size_t n {w.letters.size()};
        std::vector<char> r(n, 0);
        std::vector<std::vector<char>> c;
        for (const auto &child: f) c.push_back(evaluate(child, w, m));
        const auto next {[&](const size_t i) { return i + 1 < n ? i + 1 : w.loop; }};
        // Fixpoint of r(i) = now(i) || (keep(i) && r(next(i))), least (init 0) or greatest (init 1)
        const auto fixpoint {[&](const char init, const auto &now, const auto &keep) {
            std::fill(r.begin(), r.end(), init);
            for (size_t k {}; k < 2 * n + 2; ++k) for (size_t i {n}; i-- > 0;) r[i] = now(i) || (keep(i) && r[next(i)]);
        }};
        const auto yes {[](size_t) { return true; }};
        const auto no {[](size_t) { return false; }};
        const auto is {[&c](const size_t k) { return [&c, k](const size_t i) { return c[k][i] != 0; }; }};
        const auto both {[&c](const size_t i) { return c[0][i] && c[1][i]; }};
        switch (f.kind()) {
            case spot::op::tt: std::fill(r.begin(), r.end(), 1); break;
            case spot::op::ff: break;
            case spot::op::ap:
                for (size_t i {}; i < n; ++i) {
                    r[i] = m.findTransition(f.ap_name()) ? w.letters[i].second == f.ap_name()
                           : parseCondition(f.ap_name(), [&m](const std::string &p) { return m.placeIndex(p); })(w.letters[i].first);
                }
                break;
            case spot::op::Not: for (size_t i {}; i < n; ++i) r[i] = !c[0][i]; break;
            case spot::op::And: for (size_t i {}; i < n; ++i) { r[i] = 1; for (const auto &x: c) r[i] &= x[i]; } break;
            case spot::op::Or: for (size_t i {}; i < n; ++i) for (const auto &x: c) r[i] |= x[i]; break;
            case spot::op::Implies: for (size_t i {}; i < n; ++i) r[i] = !c[0][i] || c[1][i]; break;
            case spot::op::F: fixpoint(0, is(0), yes); break;
            case spot::op::G: fixpoint(1, no, is(0)); break;
            case spot::op::U: fixpoint(0, is(1), is(0)); break;
            case spot::op::W: fixpoint(1, is(1), is(0)); break;
            case spot::op::R: fixpoint(1, both, is(1)); break;
            case spot::op::M: fixpoint(0, both, is(1)); break;
            default: throw std::logic_error("operator not handled");
        }
        return r;
    }

    bool satisfies(const std::string &formula, const Word &w, const RobotModule &m) {
        const auto parsed {spot::parse_infix_psl(formula)};
        if (!parsed.errors.empty()) throw std::logic_error("formula of the test");
        return evaluate(parsed.f, w, m)[0];
    }

    /*
     * Is there a joint behaviour fulfilling the goals? On the full product of the markings and of the automata: for each set
     * of robots that end up stopped, a component reached where the others all progress without them.
     */
    bool bruteForceLtl(const std::vector<RobotModule> &modules, const std::vector<Goal> &goals) {
        const size_t n {modules.size()};
        std::vector<Automaton> automata;
        std::vector<Condition> finals(n);
        for (size_t r {}; r < n; ++r) {
            std::vector<std::string> names;
            for (const auto &t: modules[r].transitions()) names.push_back(t.name);
            if (goals[r].ltl) automata.push_back(translateLtl(goals[r].text, modules[r].places(), names));
            else {
                automata.push_back(Automaton::trivial(goals[r].text.empty()));
                finals[r] = parseCondition(goals[r].text, [&](const std::string &p) { return modules[r].placeIndex(p); });
            }
        }
        using State = std::vector<std::pair<std::vector<unsigned>, uint32_t>>;
        struct Move { size_t target; unsigned members, accepting; };
        std::map<State, size_t> index;
        std::vector<State> states;
        std::vector<std::vector<Move>> moves;
        const auto add {[&](const State &s) {
            const auto [it, inserted] {index.emplace(s, states.size())};
            if (inserted) states.push_back(s);
            return it->second;
        }};
        const auto marking {[](const std::vector<unsigned> &tokens) {
            Marking m {tokens.size()};
            for (size_t i {}; i < tokens.size(); ++i) m.setTokens(i, tokens[i]);
            return m;
        }};
        State first;
        for (size_t r {}; r < n; ++r) first.emplace_back(key({modules[r].marking()})[0], automata[r].initial);
        add(first);
        std::map<std::string, std::vector<size_t>> actions;
        for (size_t r {}; r < n; ++r) for (const auto &t: modules[r].transitions()) {
            actions[t.sync ? t.name : std::to_string(r) + "/" + t.name].push_back(r);
        }
        for (size_t s {}; s < states.size(); ++s) {
            moves.emplace_back();
            for (const auto &[action, members]: actions) {
                const std::string name {action.substr(action.find('/') + 1)};
                std::vector<State> reached {states[s]};
                unsigned set {};
                for (const auto r: members) {
                    set |= 1u << r;
                    const auto &[tokens, q] {states[s][r]};
                    const Transition &t {*modules[r].findTransition(name)};
                    auto after {tokens};
                    bool ok {true};
                    for (const auto &[p, w]: t.inputs) { ok = ok && after[p] >= w; after[p] -= w; }
                    for (const auto &[p, w]: t.outputs) after[p] += w;
                    std::vector<State> next;
                    if (ok) for (const auto target: automata[r].successors(q, automata[r].letter(marking(tokens), name))) {
                        for (auto state: reached) {
                            state[r] = {after, target};
                            next.push_back(state);
                        }
                    }
                    reached = std::move(next);
                }
                for (const auto &state: reached) {
                    unsigned accepting {};
                    for (const auto r: members) if (automata[r].accepting[state[r].second]) accepting |= 1u << r;
                    const size_t target {add(state)};
                    moves[s].push_back({target, set, accepting});
                }
            }
        }
        for (unsigned stopped {}; stopped < 1u << n; ++stopped) {
            const unsigned others {((1u << n) - 1) & ~stopped};
            // Reachability without the stopped robots
            const auto closure {[&](const size_t from) {
                std::vector<char> seen(states.size(), 0);
                std::vector<size_t> stack {from};
                seen[from] = 1;
                while (!stack.empty()) {
                    const size_t s {stack.back()};
                    stack.pop_back();
                    for (const auto &m: moves[s]) if (!(m.members & stopped) && !seen[m.target]) { seen[m.target] = 1; stack.push_back(m.target); }
                }
                return seen;
            }};
            std::vector<std::vector<char>> reach;
            for (size_t s {}; s < states.size(); ++s) reach.push_back(closure(s));
            for (size_t s {}; s < states.size(); ++s) {
                bool ok {true};
                for (size_t r {}; r < n && ok; ++r) {
                    if (!(stopped >> r & 1)) continue;
                    const Marking m {marking(states[s][r].first)};
                    ok = finals[r] ? finals[r](m) : !goals[r].keep_moving
                                                    && automata[r].acceptsForever(states[s][r].second, automata[r].letter(m, ""));
                }
                if (!ok) continue;
                unsigned progress {};
                for (size_t u {}; u < states.size(); ++u) {
                    if (!reach[s][u] || !reach[u][s]) continue;
                    for (const auto &m: moves[u]) if (!(m.members & stopped) && reach[m.target][s]) progress |= m.accepting;
                }
                if ((progress & others) == others) return true;
            }
        }
        return false;
    }

    // Performs the plan and returns the behaviour of each robot; checks that the loop can be repeated
    std::vector<Word> perform(std::vector<RobotModule> &modules, const Plan &plan) {
        std::vector<Word> words(modules.size());
        const auto run {[&](const bool loop) {
            for (const auto &step: plan.steps) {
                if (step.loop != loop) continue;
                for (const auto r: step.robots) {
                    words[r].letters.emplace_back(modules[r].marking(), step.transition);
                    if (!modules[r].fire(step.transition)) throw std::runtime_error(step.transition + " is not enabled");
                }
                for (size_t r {}; r < modules.size(); ++r) { // All the robots sharing it take part
                    const auto *t {modules[r].findTransition(step.transition)};
                    const bool in {std::find(step.robots.begin(), step.robots.end(), r) != step.robots.end()};
                    if (t && t->sync && !in) throw std::runtime_error(step.transition + " without one of its robots");
                }
            }
        }};
        run(false);
        std::vector<Marking> start;
        for (size_t r {}; r < modules.size(); ++r) {
            start.push_back(modules[r].marking());
            words[r].loop = words[r].letters.size();
        }
        run(true);
        for (size_t r {}; r < modules.size(); ++r) {
            if (!(modules[r].marking() == start[r])) throw std::runtime_error("the loop does not come back");
            if (words[r].letters.size() == words[r].loop) words[r].letters.emplace_back(start[r], ""); // Stopped
        }
        return words;
    }

    // Two rooms visited by turns, the door between them being shared
    const std::string walker {
        "Places Marquage : 1; left Marquage : 0; right, hall End Transitions out, in_right, back, in_left End "
        "Input out [ left ] in_right [ hall ] back [ right ] in_left [ hall ] End "
        "Output out [ hall ] in_right [ right ] back [ hall ] in_left [ left ] End Sync in_right End"};
    const std::string door {
        "Places Marquage : 1; ready Marquage : 0; used End Transitions in_right, reset End "
        "Input in_right [ ready ] reset [ used ] End Output in_right [ used ] reset [ ready ] End Sync in_right End"};
}

TEST(Ltl, Syntax) {
    const std::vector<std::string> places {"a", "F1", "G"}, transitions {"t", "FF2"};
    for (const auto *good: {"G F a", "[]<>a", "GFa", "a >= 2 U (F1==0)", "G(t -> F FF2)", "\"G\" || a", "a <-> t", "F1 W a"}) {
        EXPECT_NO_THROW(translateLtl(good, places, transitions)) << good;
    }
    for (const auto *bad: {"G F", "X a", "unknown", "a >= ", "\"a", "{a;a}|->a"}) {
        EXPECT_THROW(translateLtl(bad, places, transitions), std::invalid_argument) << bad;
    }
}

TEST(Ltl, PatrolWithSynchronisation) {
    std::vector<RobotModule> m;
    m.push_back(parse(walker));
    m.push_back(parse(door));
    Plan plan;
    ASSERT_EQ(planMission({&m[0], &m[1]}, {Goal {"G F left && G F right", true, true}, ""}, plan).status, SearchResult::Status::found);
    const auto words {perform(m, plan)};
    EXPECT_TRUE(satisfies("G F left && G F right", words[0], m[0]));
    EXPECT_DOUBLE_EQ(plan.period, 4); // out, in_right, back, in_left; the door resets meanwhile
}

TEST(Ltl, StoppingIsNotPatrolling) {
    auto m {parse(walker)}, d {parse(door)};
    Plan plan;
    // Already there: a robot allowed to stop has nothing to do...
    planMission({&m, &d}, {Goal {"G F left", true}, ""}, plan);
    EXPECT_TRUE(plan.steps.empty());
    // ... but a patrol has to come back
    ASSERT_EQ(planMission({&m, &d}, {Goal {"G F left", true, true}, ""}, plan).status, SearchResult::Status::found);
    EXPECT_FALSE(plan.steps.empty() || !plan.steps[0].loop); // It starts in the loop
    EXPECT_EQ(std::count_if(plan.steps.begin(), plan.steps.end(), [](const PlanStep &s) { return s.loop; }), 2); // out, in_left
}

TEST(Ltl, RobotsThatAreNotNeededAreLeftOut) {
    // A door shared by two walkers; only the first one has a goal
    const auto guard {[](const std::string &i) {
        return parse("Places Marquage : 1; left Marquage : 0; right End Transitions go" + i + ", back" + i + " End Input go" + i
                     + " [ left ] back" + i + " [ right ] End Output go" + i + " [ right ] back" + i + " [ left ] End Sync go" + i
                     + ", back" + i + " End");
    }};
    const std::string ts {"go1, back1, go2, back2"};
    std::vector<RobotModule> m;
    m.push_back(guard("2"));
    m.push_back(guard("1"));
    m.push_back(parse("Places Marquage : 1; p End Transitions " + ts + " End Input go1 [ p ] back1 [ p ] go2 [ p ] back2 [ p ] End "
                      "Output go1 [ p ] back1 [ p ] go2 [ p ] back2 [ p ] End Sync " + ts + " End"));
    Plan plan;
    ASSERT_EQ(planMission({&m[0], &m[1], &m[2]}, {"", Goal {"G F left && G F right", true, true}, ""}, plan).status, SearchResult::Status::found);
    EXPECT_EQ(plan.steps.size(), 2u);
    for (const auto &step: plan.steps) EXPECT_EQ(step.robots, (std::vector<size_t> {1, 2}));
}

TEST(Ltl, ResumeRemembersWhatHasBeenDone) {
    auto m {parse("Places Marquage : 1; a Marquage : 0; b, c End Transitions ab, bc End "
                  "Input ab [ a ] bc [ b ] End Output ab [ b ] bc [ c ] End Sync End")};
    const Goal goal {"F b && F c", true};
    m.prepare(goal);
    ASSERT_TRUE(m.fire("ab"));
    ASSERT_TRUE(m.fire("bc"));
    EXPECT_TRUE(m.expand(m.prepare(goal, {}, true)).goal); // b has been visited
    EXPECT_FALSE(m.expand(m.prepare(goal)).goal);          // A new mission: b is no longer reachable
    const Goal safety {"G !b", true};
    auto n {clone(m)};
    n.setMarking([] { Marking x {3}; x.setTokens(0, 1); return x; }());
    n.prepare(safety);
    n.fire("ab");
    EXPECT_FALSE(n.expand(n.prepare(safety, {}, true)).goal); // Already violated
}

TEST(Ltl, RandomNetsAgreeWithFullProduct) {
    std::mt19937 rng {7};
    const std::vector<std::string> templates {
        "G F P", "G F P && G F Q", "F P && F Q", "F G P", "G !P", "!P U Q", "G (P -> F Q)", "F P && G (P -> G !Q)",
        "G F \"T\"", "G F \"T\" && G !P", "G (\"T\" -> F P)", "P W Q", "F (P && F (Q && F P))", "(G F P) -> (G F Q)"};
    int found {}, unreachable {}, loops {}, sync_loops {}, mixed {}, stopped_with_loops {};
    for (int round {}; round < 6000; ++round) {
        const size_t n {rng() % 4 == 0 ? 3u : 2u};
        std::vector<RobotModule> modules;
        std::vector<RobotModule *> pointers;
        std::vector<Goal> goals;
        modules.reserve(n);
        for (size_t r {}; r < n; ++r) {
            do modules.push_back(randomModule(rng, 4, 3 + static_cast<int>(rng() % 2), {"s0", "s1", "s2"}, false));
            while (modules.back().marking().getTokens(0) > 1 && (modules.pop_back(), true)); // One token: small products
            pointers.push_back(&modules.back());
            const auto kind {rng() % 8};
            if (kind == 0) goals.emplace_back("");
            else if (kind == 1) goals.emplace_back("p" + std::to_string(rng() % 4));
            else {
                std::string f {templates[rng() % templates.size()]};
                const unsigned p {static_cast<unsigned>(rng() % 4)}, q {static_cast<unsigned>((p + 1 + rng() % 3) % 4)};
                const auto &ts {modules.back().transitions()};
                const std::string t {ts[rng() % ts.size()].name};
                std::string text;
                for (const char c: f) text += c == 'P' ? "p" + std::to_string(p) : c == 'Q' ? "p" + std::to_string(q) : c == 'T' ? t : std::string(1, c);
                goals.emplace_back(text, true, rng() % 2 == 0);
            }
        }
        std::vector<RobotModule> copies;
        for (const auto &m: modules) copies.push_back(clone(m));
        std::string context {"round " + std::to_string(round)};
        for (const auto &g: goals) context += " | " + g.text + (g.keep_moving ? " (moving)" : "");
        const bool expected {bruteForceLtl(copies, goals)};
        Plan plan;
        SearchResult result;
        ASSERT_NO_THROW(result = planMission(pointers, goals, plan)) << context;
        ASSERT_EQ(result.status == SearchResult::Status::found, expected) << context;
        if (!expected) {
            ++unreachable;
            continue;
        }
        ++found;
        std::vector<Word> words;
        ASSERT_NO_THROW(words = perform(copies, plan)) << context;
        size_t stopped {};
        for (size_t r {}; r < n; ++r) {
            const bool stops {words[r].letters.back().second.empty()};
            stopped += stops;
            if (goals[r].ltl) {
                ASSERT_TRUE(satisfies(goals[r].text, words[r], copies[r])) << context;
                ASSERT_FALSE(goals[r].keep_moving && stops) << context;
            } else if (!goals[r].text.empty()) {
                ASSERT_TRUE(stops) << context;
                ASSERT_TRUE(satisfies("F G " + goals[r].text, words[r], copies[r])) << context;
            }
        }
        loops += stopped < n;
        sync_loops += !result.loop.empty();
        mixed += !result.loop.empty() && !result.syncs.empty();
        stopped_with_loops += !result.loop.empty() && stopped > 0;
    }
    // All the cases must occur
    std::cout << found << " found, " << unreachable << " unreachable, " << loops << " with loops, " << sync_loops << " with synchronised loops, "
              << mixed << " after other synchronisations, " << stopped_with_loops << " with a stopped robot\n";
    EXPECT_GT(found, 500);
    EXPECT_GT(unreachable, 500);
    EXPECT_GT(sync_loops, 100);
    EXPECT_GT(mixed, 10);
    EXPECT_GT(stopped_with_loops, 10);
}
#endif

// ---- Durations

namespace {
    void randomDurations(std::mt19937 &rng, std::vector<RobotModule> &modules) {
        for (auto &m: modules) {
            std::vector<std::string> names;
            for (const auto &t: m.transitions()) names.push_back(t.name);
            for (const auto &name: names) m.setDuration(name, 1 + static_cast<double>(rng() % 6));
        }
    }

    /*
     * The same system, time unit by time unit: a robot is idle in a marking, or will be in it after some time. Minimal
     * duration to fulfil the conditions with all the robots idle, -1 if it is impossible.
     */
    int bruteForceMakespan(std::vector<RobotModule> &modules, const std::vector<std::string> &goals) {
        const size_t n {modules.size()};
        std::vector<Condition> conditions;
        std::map<std::string, std::vector<size_t>> members;
        for (size_t r {}; r < n; ++r) {
            conditions.push_back(parseCondition(goals[r], [&](const std::string &p) { return modules[r].placeIndex(p); }));
            for (const auto &t: modules[r].transitions()) members[t.sync ? t.name : std::to_string(r) + "/" + t.name].push_back(r);
        }
        struct Robot { std::vector<unsigned> tokens; int busy; auto operator<=>(const Robot &) const = default; };
        using State = std::vector<Robot>;
        State first;
        for (size_t r {}; r < n; ++r) first.push_back({key({modules[r].marking()})[0], 0});
        std::set<State> now {first}, seen {first};
        for (int time {}; !now.empty(); ++time) {
            std::vector<State> todo {now.begin(), now.end()}; // Everything that can be started now
            while (!todo.empty()) {
                const State s {todo.back()};
                todo.pop_back();
                for (const auto &[action, list]: members) {
                    State next {s};
                    int duration {};
                    bool ok {true};
                    for (const auto r: list) {
                        const Transition &t {*modules[r].findTransition(action.substr(action.find('/') + 1))};
                        ok = ok && s[r].busy == 0;
                        for (const auto &[p, w]: t.inputs) { ok = ok && next[r].tokens[p] >= w; next[r].tokens[p] -= w; }
                        for (const auto &[p, w]: t.outputs) next[r].tokens[p] += w;
                        duration = std::max(duration, static_cast<int>(t.duration));
                    }
                    if (!ok) continue;
                    for (const auto r: list) next[r].busy = duration;
                    if (seen.insert(next).second) { now.insert(next); todo.push_back(next); }
                }
            }
            std::set<State> later;
            for (const auto &s: now) {
                bool goal {true};
                for (size_t r {}; r < n && goal; ++r) {
                    Marking m {s[r].tokens.size()};
                    for (size_t i {}; i < s[r].tokens.size(); ++i) m.setTokens(i, s[r].tokens[i]);
                    goal = s[r].busy == 0 && conditions[r](m);
                }
                if (goal) return time;
                State next {s};
                for (auto &robot: next) robot.busy = std::max(0, robot.busy - 1);
                if (seen.insert(next).second) later.insert(next);
            }
            now = std::move(later);
        }
        return -1;
    }
}

TEST(Durations, MakespanIsMinimal) {
    std::mt19937 rng {3};
    int found {}, shorter {}, with_sync {};
    for (int round {}; round < 5000; ++round) {
        const size_t n {rng() % 4 == 0 ? 3u : 2u};
        std::vector<RobotModule> modules;
        std::vector<RobotModule *> pointers;
        std::vector<std::string> goals;
        modules.reserve(n);
        for (size_t r {}; r < n; ++r) {
            do modules.push_back(randomModule(rng, 5, 5, {"s0", "s1", "s2", "s3"}, false));
            while (modules.back().marking().getTokens(0) > 1 && (modules.pop_back(), true));
            pointers.push_back(&modules.back());
            goals.push_back(rng() % 5 ? "p" + std::to_string(rng() % 5) : "");
        }
        randomDurations(rng, modules);
        const int expected {bruteForceMakespan(modules, goals)};
        Plan simple, plan;
        bool optimal {false};
        const std::vector<Goal> all {goals.begin(), goals.end()};
        planMission(pointers, all, simple);
        const auto result {planMission(pointers, all, plan, 100, &optimal)};
        ASSERT_EQ(result.status == SearchResult::Status::found, expected >= 0) << "round " << round;
        if (expected < 0) continue;
        ++found;
        ASSERT_TRUE(optimal) << "round " << round;
        ASSERT_DOUBLE_EQ(plan.makespan, expected) << "round " << round << ", simple plan: " << simple.makespan;
        shorter += plan.makespan < simple.makespan;
        for (const auto &step: plan.steps) {
            with_sync += step.robots.size() > 1;
            for (const auto r: step.robots) ASSERT_TRUE(modules[r].fire(step.transition)) << "round " << round;
        }
        for (size_t r {}; r < n; ++r) {
            ASSERT_TRUE(parseCondition(goals[r], [&](const std::string &p) { return modules[r].placeIndex(p); })(modules[r].marking()));
        }
    }
    std::cout << found << " found, " << shorter << " shorter than with the fewest synchronisations, " << with_sync << " common steps\n";
    EXPECT_GT(found, 500);
    EXPECT_GT(shorter, 10);
    EXPECT_GT(with_sync, 100);
}

#ifdef DSS_WITH_SPOT
namespace {
    // Shortest lap coming back to the same state, time unit by time unit, every robot moving and progressing in it or being
    // able to stop: the period of a plan must not be longer. -1 if there is none
    int bruteForcePeriod(std::vector<RobotModule> &modules, const std::vector<Goal> &goals) {
        const size_t n {modules.size()};
        std::vector<Automaton> automata;
        std::map<std::string, std::vector<size_t>> members;
        for (size_t r {}; r < n; ++r) {
            std::vector<std::string> names;
            for (const auto &t: modules[r].transitions()) {
                names.push_back(t.name);
                members[t.sync ? t.name : std::to_string(r) + "/" + t.name].push_back(r);
            }
            automata.push_back(goals[r].ltl ? translateLtl(goals[r].text, modules[r].places(), names) : Automaton::trivial(true));
        }
        struct Robot { std::vector<unsigned> tokens; uint32_t q; int busy; auto operator<=>(const Robot &) const = default; };
        using State = std::vector<Robot>;
        const auto marking {[](const Robot &robot) {
            Marking m {robot.tokens.size()};
            for (size_t i {}; i < robot.tokens.size(); ++i) m.setTokens(i, robot.tokens[i]);
            return m;
        }};
        std::map<State, size_t> index;
        std::vector<State> states;
        struct Arc { size_t target; unsigned members, accepting; int time; };
        std::vector<std::vector<Arc>> arcs;
        const auto add {[&](const State &s) {
            const auto [it, inserted] {index.emplace(s, states.size())};
            if (inserted) states.push_back(s);
            return it->second;
        }};
        State first;
        for (size_t r {}; r < n; ++r) first.push_back({key({modules[r].marking()})[0], automata[r].initial, 0});
        add(first);
        for (size_t i {}; i < states.size(); ++i) {
            if (states.size() > 600) return -2; // Too large for this test
            const State s {states[i]};
            std::vector<Arc> out;
            for (const auto &[action, list]: members) {
                const std::string name {action.substr(action.find('/') + 1)};
                int duration {};
                unsigned set {};
                std::vector<State> reached {s};
                for (const auto r: list) {
                    const Transition &t {*modules[r].findTransition(name)};
                    duration = std::max(duration, static_cast<int>(t.duration));
                    set |= 1u << r;
                    Robot after {s[r]};
                    bool ok {s[r].busy == 0};
                    for (const auto &[p, w]: t.inputs) { ok = ok && after.tokens[p] >= w; after.tokens[p] -= w; }
                    for (const auto &[p, w]: t.outputs) after.tokens[p] += w;
                    std::vector<State> next;
                    if (ok) for (const auto q: automata[r].successors(s[r].q, automata[r].letter(marking(s[r]), name))) {
                        for (auto state: reached) {
                            after.q = q;
                            state[r] = after;
                            next.push_back(state);
                        }
                    }
                    reached = std::move(next);
                }
                for (auto &state: reached) {
                    unsigned accepting {};
                    for (const auto r: list) {
                        state[r].busy = duration;
                        if (automata[r].accepting[state[r].q]) accepting |= 1u << r;
                    }
                    out.push_back({add(state), set, accepting, 0});
                }
            }
            State next {s};
            for (auto &robot: next) robot.busy = std::max(0, robot.busy - 1);
            out.push_back({add(next), 0, 0, 1});
            arcs.push_back(std::move(out));
        }
        int best {-1};
        for (size_t start {}; start < states.size(); ++start) {
            // 0-1 BFS on (state, robots having moved, having progressed)
            std::deque<std::pair<std::array<size_t, 3>, int>> queue {{{start, 0, 0}, 0}};
            std::set<std::array<size_t, 3>> done;
            while (!queue.empty()) {
                const auto [node, time] {queue.front()};
                queue.pop_front();
                if ((best >= 0 && time >= best) || !done.insert(node).second) continue;
                if (node[0] == start && node[1] == node[2] && (time > 0 || done.size() == 1)) {
                    bool ok {true};
                    for (size_t r {}; r < n && ok; ++r) {
                        const Robot &robot {states[start][r]};
                        ok = node[1] >> r & 1 || (!goals[r].keep_moving && robot.busy == 0
                                                  && automata[r].acceptsForever(robot.q, automata[r].letter(marking(robot), "")));
                    }
                    if (ok) {
                        best = time;
                        break;
                    }
                }
                for (const auto &arc: arcs[node[0]]) {
                    const std::pair<std::array<size_t, 3>, int> next {{arc.target, node[1] | arc.members, node[2] | arc.accepting}, time + arc.time};
                    if (arc.time) queue.push_back(next);
                    else queue.push_front(next);
                }
            }
        }
        return best;
    }
}

TEST(Durations, PeriodIsShort) {
    std::mt19937 rng {5};
    const std::vector<std::string> templates {"G F P && G F Q", "G F P && G F Q", "G F P", "G F \"T\""};
    int compared {}, shorter {}, longer {}, proven {}, proven_wrong {}, with_sync {};
    for (int round {}; round < 1500; ++round) {
        const size_t n {2};
        std::vector<RobotModule> modules;
        std::vector<RobotModule *> pointers;
        std::vector<Goal> goals;
        modules.reserve(n);
        for (size_t r {}; r < n; ++r) {
            do modules.push_back(randomModule(rng, 4, 4, {"s0", "s1", "s2"}, false));
            while (modules.back().marking().getTokens(0) > 1 && (modules.pop_back(), true));
            pointers.push_back(&modules.back());
            if (r && rng() % 3 == 0) { goals.emplace_back(""); continue; }
            const unsigned p {static_cast<unsigned>(rng() % 4)}, q {static_cast<unsigned>((p + 1 + rng() % 3) % 4)};
            const auto &ts {modules.back().transitions()};
            const std::string t {ts[rng() % ts.size()].name};
            std::string text;
            for (const char c: templates[rng() % templates.size()]) {
                text += c == 'P' ? "p" + std::to_string(p) : c == 'Q' ? "p" + std::to_string(q) : c == 'T' ? t : std::string(1, c);
            }
            goals.emplace_back(text, true, true);
        }
        randomDurations(rng, modules);
        std::vector<RobotModule> copies;
        for (const auto &m: modules) copies.push_back(clone(m));
        Plan simple, plan;
        bool optimal {false};
        if (planMission(pointers, goals, simple).status != SearchResult::Status::found) continue;
        planMission(pointers, goals, plan, 100, &optimal);
        ASSERT_LE(plan.period, simple.period + 1e-6) << "round " << round;
        std::vector<Word> words;
        ASSERT_NO_THROW(words = perform(copies, plan)) << "round " << round;
        for (size_t r {}; r < n; ++r) ASSERT_TRUE(!goals[r].ltl || satisfies(goals[r].text, words[r], copies[r])) << "round " << round;
        shorter += plan.period < simple.period - 1e-6;
        with_sync += std::any_of(plan.steps.begin(), plan.steps.end(), [](const PlanStep &s) { return s.loop && s.robots.size() > 1; });
        const int expected {bruteForcePeriod(modules, goals)};
        if (expected == -2) continue;
        ASSERT_GE(expected, 0) << "round " << round;
        ++compared;
        proven += optimal;
        longer += plan.period > expected + 1e-6;
        proven_wrong += optimal && plan.period > expected + 1e-6;
    }
    std::cout << compared << " compared, " << shorter << " shorter than the simple plan, " << with_sync << " with synchronised loops, " << proven
              << " proven minimal, " << longer << " longer than the exhaustive search\n";
    EXPECT_GT(compared, 100);
    EXPECT_GT(shorter, 10);
    EXPECT_GT(with_sync, 10);
    EXPECT_EQ(proven_wrong, 0);
    EXPECT_EQ(longer, 0);
}
#endif

// ---- Coordinator

TEST(Planner, GoalsOfARobotAreCombined) {
    EXPECT_EQ(combineGoals({}).text, "");
    const Goal final {combineGoals({{"a"}, {" "}, {"b || c"}})};
    EXPECT_EQ(final.text, "(a) && (b || c)");
    EXPECT_FALSE(final.ltl);
    const Goal ltl {combineGoals({{"a"}, {"G F b", true, true}})};
    EXPECT_EQ(ltl.text, "F G (a) && (G F b)");
    EXPECT_TRUE(ltl.ltl && ltl.keep_moving);
}

// The local states of several products are requested together, each one once
TEST(Planner, ExpansionsAreBatched) {
    constexpr uint32_t length {300}; // Two robots, each one going through its own states
    SearchProblem problem;
    problem.initial = {0, 0};
    problem.syncs = {{"a"}, {"b"}};
    std::vector<std::set<uint32_t>> asked(2);
    size_t calls {};
    problem.expand = [&](const std::vector<std::vector<uint32_t>> &states) {
        ++calls;
        std::vector<std::vector<Expansion>> result(2);
        for (size_t r {}; r < 2; ++r) {
            for (const auto s: states[r]) {
                EXPECT_TRUE(asked[r].insert(s).second) << "state " << s << " requested twice";
                auto &expansion {result[r].emplace_back()};
                expansion.goal = s == length;
                if (s < length) expansion.firings.push_back({r ? "b" : "a", s + 1, false});
            }
        }
        return result;
    };
    const auto result {search(problem)};
    EXPECT_EQ(result.status, SearchResult::Status::found);
    EXPECT_EQ(result.syncs.size(), 2 * length);
    EXPECT_LT(calls, 2 * length);
    std::cout << result.explored << " products, " << calls << " requests\n";
}
