#ifndef ROS2DSS_PLANNER_AUTOMATON_H
#define ROS2DSS_PLANNER_AUTOMATON_H

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include "Condition.h"

namespace dss {
    /*
     * Büchi automaton reading the behaviour of a robot: one letter per transition fired, made of the marking it is fired
     * from and of the transition itself. A robot that stops forever repeats its last marking without a transition.
     */
    class Automaton {
    public:
        struct Proposition {
            Condition condition;    // On the marking, or
            std::string transition; // the transition being fired (if condition is empty)
        };
        struct Edge {
            uint64_t positive, negative; // Propositions that must be true, false
            uint32_t target;
        };
        using Letter = uint64_t;

        std::vector<Proposition> propositions; // At most 64
        std::vector<std::vector<Edge>> edges;  // Per state
        std::vector<char> accepting;           // Per state
        uint32_t initial {};

        // Accepts everything (accept), or no infinite behaviour
        static Automaton trivial(bool accept);

        // transition: empty if the robot does not move
        [[nodiscard]] Letter letter(const Marking &marking, const std::string &transition) const;
        [[nodiscard]] std::vector<uint32_t> successors(uint32_t state, Letter letter) const;
        // The letter repeated forever is accepted from state
        [[nodiscard]] bool acceptsForever(uint32_t state, Letter letter) const;
        // The same automaton, starting from any of these states
        [[nodiscard]] Automaton startingFrom(const std::vector<uint32_t> &states) const;

    private:
        mutable std::unordered_map<Letter, std::vector<char>> m_forever; // Cache of acceptsForever()
    };

    // True if the LTL goals are available (built with Spot)
    bool ltlAvailable();

    /*
     * Automaton of an LTL formula without X. Its atomic propositions are conditions "place op number", places (p >= 1)
     * and transitions (true when the robot fires it). A name that is also an operator (F, G, U...) must be double-quoted.
     * @throws std::invalid_argument if the formula is invalid
     */
    Automaton translateLtl(const std::string &formula, const std::vector<std::string> &places,
                           const std::vector<std::string> &transitions);
}
#endif
