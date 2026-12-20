#include <algorithm>
#include <cctype>
#include <set>
#include <sstream>
#include <stdexcept>
#include "Automaton.h"

#ifdef DSS_WITH_SPOT
#include <spot/misc/minato.hh>
#include <spot/tl/parse.hh>
#include <spot/twaalgos/translate.hh>
#endif

namespace dss {
    Automaton Automaton::trivial(const bool accept) {
        Automaton a;
        a.edges = {{{0, 0, 0}}};
        a.accepting = {accept};
        return a;
    }

    Automaton::Letter Automaton::letter(const Marking &marking, const std::string &transition) const {
        Letter result {};
        for (size_t i {}; i < propositions.size(); ++i) {
            const auto &p {propositions[i]};
            if (p.condition ? p.condition(marking) : p.transition == transition) result |= Letter {1} << i;
        }
        return result;
    }

    std::vector<uint32_t> Automaton::successors(const uint32_t state, const Letter letter) const {
        std::vector<uint32_t> result;
        for (const auto &e: edges[state]) {
            if ((letter & e.positive) == e.positive && (letter & e.negative) == 0
                && std::find(result.begin(), result.end(), e.target) == result.end()) result.push_back(e.target);
        }
        return result;
    }

    bool Automaton::acceptsForever(const uint32_t state, const Letter letter) const {
        const auto it {m_forever.find(letter)};
        if (it != m_forever.end()) return it->second[state];
        // States reached from q in at least one step
        const size_t n {edges.size()};
        std::vector<std::vector<char>> reached(n, std::vector<char>(n, 0));
        for (uint32_t q {}; q < n; ++q) {
            std::vector<uint32_t> stack {q};
            while (!stack.empty()) {
                const uint32_t current {stack.back()};
                stack.pop_back();
                for (const auto next: successors(current, letter)) {
                    if (!reached[q][next]) {
                        reached[q][next] = 1;
                        stack.push_back(next);
                    }
                }
            }
        }
        std::vector<char> result(n, 0);
        for (size_t q {}; q < n; ++q) {
            for (size_t a {}; a < n; ++a) result[q] |= accepting[a] && reached[q][a] && reached[a][a];
        }
        return m_forever.emplace(letter, std::move(result)).first->second[state];
    }

    Automaton Automaton::startingFrom(const std::vector<uint32_t> &states) const {
        Automaton result {*this};
        result.m_forever.clear();
        if (states.size() == 1) {
            result.initial = states[0];
            return result;
        }
        result.initial = static_cast<uint32_t>(edges.size());
        result.edges.emplace_back();
        result.accepting.push_back(0);
        for (const auto q: states) result.edges.back().insert(result.edges.back().end(), edges[q].begin(), edges[q].end());
        return result;
    }

#ifdef DSS_WITH_SPOT
    bool ltlAvailable() { return true; }

    namespace {
        // Double-quotes the comparisons and the known names, so that Spot reads each one as an atomic proposition
        // (FF1 would otherwise be read F F "1")
        std::string quoteNames(const std::string &text, const std::set<std::string> &names) {
            static const std::set<std::string> reserved {"F", "G", "X", "U", "R", "W", "M", "V", "true", "false", "xor"};
            const auto is_word {[](const char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; }};
            std::string result;
            for (size_t i {}; i < text.size();) {
                if (text[i] == '"') { // Already quoted
                    const size_t end {text.find('"', i + 1)};
                    if (end == std::string::npos) throw std::invalid_argument("formula '" + text + "': missing '\"'");
                    result += text.substr(i, end + 1 - i);
                    i = end + 1;
                    continue;
                }
                if (!is_word(text[i])) {
                    result += text[i++];
                    continue;
                }
                size_t end {i};
                while (end < text.size() && is_word(text[end])) ++end;
                const std::string word {text.substr(i, end - i)};
                // place op number?
                size_t j {end};
                const auto skip {[&] { while (j < text.size() && std::isspace(static_cast<unsigned char>(text[j]))) ++j; }};
                skip();
                std::string op;
                for (const char *candidate: {"==", "!=", "<=", ">=", "<", ">"}) {
                    if (op.empty() && text.compare(j, std::char_traits<char>::length(candidate), candidate) == 0) op = candidate;
                }
                j += op.size();
                skip();
                const size_t digits {j};
                while (j < text.size() && std::isdigit(static_cast<unsigned char>(text[j]))) ++j;
                if (!op.empty() && j > digits) {
                    result += '"' + word + ' ' + op + ' ' + text.substr(digits, j - digits) + '"';
                    i = j;
                } else {
                    result += names.contains(word) && !reserved.contains(word) ? '"' + word + '"' : word;
                    i = end;
                }
            }
            return result;
        }
    }

    Automaton translateLtl(const std::string &text, const std::vector<std::string> &places,
                           const std::vector<std::string> &transitions) {
        std::set<std::string> names {places.begin(), places.end()};
        names.insert(transitions.begin(), transitions.end());
        auto parsed {spot::parse_infix_psl(quoteNames(text, names))};
        if (std::ostringstream errors; parsed.format_errors(errors)) {
            throw std::invalid_argument("formula '" + text + "': " + errors.str());
        }
        if (!parsed.f.is_ltl_formula()) throw std::invalid_argument("formula '" + text + "': not an LTL formula");
        // With X, the result would depend on the steps of the robot that are not relevant
        if (!parsed.f.is_syntactic_stutter_invariant()) throw std::invalid_argument("formula '" + text + "': X is not supported");

        // Checked on the whole formula: the translation may simplify some propositions out
        const std::function<void(const spot::formula &)> check {[&](const spot::formula &f) {
            if (f.is(spot::op::ap) && !names.contains(f.ap_name())) {
                parseCondition(f.ap_name(), [&places](const std::string &name) {
                    const auto it {std::find(places.begin(), places.end(), name)};
                    return it == places.end() ? -1 : static_cast<int>(it - places.begin());
                });
            }
            for (const auto &child: f) check(child);
        }};
        check(parsed.f);

        const auto dict {spot::make_bdd_dict()};
        spot::translator translator {dict};
        translator.set_type(spot::postprocessor::BA);
        const spot::twa_graph_ptr source {translator.run(parsed.f)};
        Automaton result;
        std::unordered_map<int, size_t> index; // BDD variable -> proposition
        for (const auto &ap: source->ap()) {
            if (result.propositions.size() == 64) throw std::invalid_argument("formula '" + text + "': more than 64 propositions");
            index[dict->var_map.at(ap)] = result.propositions.size();
            const std::string &name {ap.ap_name()};
            if (std::find(transitions.begin(), transitions.end(), name) != transitions.end()) {
                result.propositions.push_back({{}, name});
            } else {
                result.propositions.push_back({parseCondition(name, [&places](const std::string &p) {
                    const auto it {std::find(places.begin(), places.end(), p)};
                    return it == places.end() ? -1 : static_cast<int>(it - places.begin());
                }), ""});
            }
        }
        result.initial = source->get_init_state_number();
        result.edges.resize(source->num_states());
        for (unsigned q {}; q < source->num_states(); ++q) {
            result.accepting.push_back(source->state_is_accepting(q));
            for (const auto &e: source->out(q)) {
                spot::minato_isop cubes {e.cond}; // One edge per conjunction of the label
                for (bdd cube {cubes.next()}; cube != bddfalse; cube = cubes.next()) {
                    Automaton::Edge edge {0, 0, e.dst};
                    while (cube != bddtrue) {
                        const uint64_t bit {uint64_t {1} << index.at(bdd_var(cube))};
                        const bool negated = bdd_high(cube) == bddfalse;
                        (negated ? edge.negative : edge.positive) |= bit;
                        cube = negated ? bdd_low(cube) : bdd_high(cube);
                    }
                    result.edges[q].push_back(edge);
                }
            }
        }
        return result;
    }
#else
    bool ltlAvailable() { return false; }

    Automaton translateLtl(const std::string &, const std::vector<std::string> &, const std::vector<std::string> &) {
        throw std::runtime_error("LTL goals are not available: ros2dss_planner has been built without Spot");
    }
#endif
}
