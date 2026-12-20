#ifndef ROS2DSS_PLANNER_ROBOTMODULE_H
#define ROS2DSS_PLANNER_ROBOTMODULE_H

#include <cstdint>
#include <functional>
#include <istream>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include "Automaton.h"
#include "Condition.h"
#include "dss/LocalGraph.h"
#include "dss/Marking.h"

namespace dss {
    // A transition of the net of a robot. Synchronised: fused with the transitions of the same name of other robots
    class Transition {
    public:
        std::string name;
        bool sync {false};
        double duration {1.0};
        std::vector<std::pair<size_t, uint32_t>> inputs, outputs; // (place, weight)
    };

    // What a robot has to do
    struct Goal {
        std::string text;         // Condition on its last marking, or LTL formula on its behaviour. Empty: nothing
        bool ltl {false};
        bool keep_moving {false}; // It must not stop forever (LTL goals)

        Goal(const char *condition) : text(condition) {}
        Goal(std::string goal = "", const bool is_ltl = false, const bool moving = false)
            : text(std::move(goal)), ltl(is_ltl), keep_moving(moving) {}
    };

    // A synchronisation offered by a local state
    struct SyncFiring {
        std::string transition;
        uint32_t target {};      // Local state reached
        bool accepting {false};  // The robot can progress towards its LTL goal on the way: it may do so forever
    };

    // What a local state of a robot offers to the search
    struct Expansion {
        bool goal {false};       // The robot can fulfil its goal without any other synchronisation
        std::vector<SyncFiring> firings;
    };

    struct LocalStep {
        std::string transition;
        double duration {};
        bool sync {false};
    };

    struct LocalPlan {
        std::vector<LocalStep> steps;
        std::vector<LocalStep> loop; // Then repeated forever. Empty: the robot stops
    };

    // ---- Timed view, to minimise the durations. An entry is the exact marking of the robot after a synchronisation (or at
    // the beginning): unlike a local state, it determines the time needed to reach the next one
    constexpr double never {std::numeric_limits<double>::infinity()};

    struct TimedFiring {
        std::string transition;
        uint32_t target {};            // Entry reached
        double delay {};               // Shortest time before being ready to fire it
        double accepting_delay {never}; // The same, progressing towards the LTL goal on the way (or by the firing)
    };

    struct TimedExpansion {
        double stop {never};           // Shortest time before the robot can stop, its goal being fulfilled
        double loop_delay {never};     // If it cannot stop: time before its shortest local loop fulfilling its goal,
        double loop_period {never};    // and duration of this loop
        bool exact {true};             // False if some local loops have not been considered
        std::vector<TimedFiring> firings;
    };

    // A synchronisation of a timed plan of a robot
    struct TimedChoice {
        std::string transition;
        uint32_t target {};
        bool accepting {false};        // Progressing on the way
    };

    /*
     * The Petri net of one robot, its current marking, and its part of the search.
     *
     * A local state stands for the component of this robot in the name of a metastate of ros2dss: an SCC of markings
     * linked by local transitions. The markings reached from it by local transitions (a LocalGraph) give everything the
     * other robots need to know: whether the goal is reachable without them, and the synchronisations that can be
     * offered. Local moves are never sent to the other robots.
     *
     * With an LTL goal, the search runs on the product of the net and of the automaton of the goal: the state of the
     * automaton is stored as the tokens of an additional place, so that the local graphs and the SCCs are the same.
     */
    class RobotModule {
    public:
        // Reads a module in the format of ros2dss. @throws std::runtime_error if it is malformed
        static RobotModule parse(std::istream &input);
        static RobotModule load(const std::string &file_name);

        [[nodiscard]] const std::vector<std::string> &places() const { return m_places; }
        [[nodiscard]] const std::vector<Transition> &transitions() const { return m_transitions; }
        [[nodiscard]] std::vector<std::string> syncTransitions() const;
        [[nodiscard]] int placeIndex(const std::string &name) const;
        [[nodiscard]] const Transition *findTransition(const std::string &name) const;
        void setDuration(const std::string &transition, double duration);
        // Limit on the markings of a local graph, and of a local plan
        void setMaxMarkings(const size_t count) { m_max_markings = count; }

        // ---- Current marking
        [[nodiscard]] const Marking &marking() const { return m_marking; }
        void setMarking(const Marking &marking) { m_marking = marking; }
        [[nodiscard]] bool canFire(const std::string &transition) const;
        bool fire(const std::string &transition);

        // ---- Search, from the current marking
        // Returns the initial local state. resume: the goal is the one of the previous search, and what the robot has
        // done since (fire()) counts. @throws std::exception if the goal is invalid or a limit is exceeded
        uint32_t prepare(const Goal &goal, const std::vector<std::string> &forbidden = {}, bool resume = false);
        Expansion expand(uint32_t state);
        // Plan firing syncs in this order, then:
        //  - if loop_syncs is empty, fulfilling the goal alone (by stopping if it is possible);
        //  - otherwise, repeating loop_syncs forever, from the local state loop_state.
        // Of minimal duration until the goal, the loop being as short as possible. Returns false if there is none
        bool localPlan(const std::vector<std::string> &syncs, const std::vector<std::string> &loop_syncs, uint32_t loop_state,
                       LocalPlan &plan) const;

        // Timed view of the same search; the initial entry is 0
        TimedExpansion expandTimed(uint32_t entry);
        // Plan making these choices, then repeating loop, or fulfilling the goal alone if loop is empty
        LocalPlan timedPlan(const std::vector<TimedChoice> &choices, const std::vector<TimedChoice> &loop) const;

    private:
        [[nodiscard]] static bool enabled(const Transition &t, const Marking &m);
        // @throws std::runtime_error if a place exceeds the capacity of a Marking (255 tokens)
        [[nodiscard]] Marking successor(const Transition &t, const Marking &m) const;
        [[nodiscard]] bool allowed(const Transition &t) const { return !m_forbidden.contains(t.name); }
        // The markings of the search have one more place: the state of the automaton of the goal
        [[nodiscard]] uint32_t automatonState(const Marking &m) const { return m.getTokens(m_places.size()); }
        [[nodiscard]] bool isAccepting(const Marking &m) const { return m_automaton.accepting[automatonState(m)]; }
        // The robot can stop forever in m
        [[nodiscard]] bool canStop(const Marking &m) const;
        // Markings of the search reached from m by t (several if the automaton is not deterministic)
        [[nodiscard]] std::vector<Marking> moves(const Transition &t, const Marking &m) const;
        uint32_t stateOf(const Marking &marking);
        [[nodiscard]] std::unique_ptr<LocalGraph> explore(const Marking &marking);
        [[nodiscard]] std::vector<const Transition *> sequenceOf(const std::vector<std::string> &syncs) const;
        class ShortestPaths;
        struct Loop {
            std::vector<LocalStep> steps;
            std::vector<Marking> markings; // The one each step is fired from
            std::pair<double, uint32_t> cost;
        };
        // Shortest loop from marking firing syncs, entering an accepting state of the automaton
        std::optional<Loop> loopFrom(const Marking &marking, const std::vector<const Transition *> &syncs) const;
        // Shortest local loop that can be reached from an entry by local transitions
        struct Alone {
            std::optional<Loop> loop;      // Starting from its nearest marking
            std::vector<LocalStep> steps;  // To reach it
            double delay {never};
            bool exact {true};
        };
        Alone loopAlone(const Marking &entry) const;
        uint32_t entryOf(const Marking &marking);

        struct MarkingHash {
            size_t operator()(const Marking &m) const { return m.hash(); }
        };

        std::vector<std::string> m_places;
        std::vector<Transition> m_transitions;
        Marking m_marking;
        size_t m_max_markings {1'000'000};

        Goal m_goal;
        Condition m_final;                  // Condition of a goal that is not LTL
        Automaton m_goal_automaton;         // From the beginning of the mission
        std::vector<uint32_t> m_progress;   // Its possible states after what the robot has done since
        Automaton m_automaton;              // Starting from them
        bool m_prepared {false};
        Marking m_start;                    // Marking the search starts from
        std::set<std::string> m_forbidden;
        std::vector<std::unique_ptr<LocalGraph>> m_graphs; // Indexed by local state
        std::vector<Marking> m_entries;
        std::unordered_map<Marking, uint32_t, MarkingHash> m_entry_index;
        mutable std::unordered_map<Marking, std::optional<Loop>, MarkingHash> m_local_loops; // Cache of loopAlone()
        // Markings of the initial SCC of each graph -> local state
        std::unordered_map<const Marking *, uint32_t, Marking::PtrHash, Marking::PtrEqual> m_states;
    };
}
#endif
