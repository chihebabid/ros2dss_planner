#include <cctype>
#include <stdexcept>
#include <string_view>
#include "Condition.h"

namespace dss {
    namespace {
        class Parser {
        public:
            Parser(const std::string &text, const std::function<int(const std::string &)> &place_index)
                : m_text(text), m_place_index(place_index) {}

            Condition parse() {
                if (skipSpaces(); atEnd()) return [](const Marking &) { return true; };
                Condition result {disjunction()};
                if (skipSpaces(); !atEnd()) fail("unexpected text");
                return result;
            }

        private:
            [[nodiscard]] bool atEnd() const { return m_pos >= m_text.size(); }

            [[noreturn]] void fail(const std::string &reason) const {
                throw std::invalid_argument("condition '" + m_text + "', position " + std::to_string(m_pos) + ": " + reason);
            }

            void skipSpaces() {
                while (!atEnd() && std::isspace(static_cast<unsigned char>(m_text[m_pos]))) ++m_pos;
            }

            bool accept(const std::string_view token) {
                skipSpaces();
                if (m_text.compare(m_pos, token.size(), token) != 0) return false;
                m_pos += token.size();
                return true;
            }

            std::string word() {
                skipSpaces();
                const size_t start {m_pos};
                while (!atEnd() && !std::isspace(static_cast<unsigned char>(m_text[m_pos]))
                       && std::string_view {"()!&|<>="}.find(m_text[m_pos]) == std::string_view::npos) ++m_pos;
                return m_text.substr(start, m_pos - start);
            }

            Condition disjunction() {
                Condition left {conjunction()};
                while (accept("||")) {
                    left = [a = std::move(left), b = conjunction()](const Marking &m) { return a(m) || b(m); };
                }
                return left;
            }

            Condition conjunction() {
                Condition left {unary()};
                while (accept("&&")) {
                    left = [a = std::move(left), b = unary()](const Marking &m) { return a(m) && b(m); };
                }
                return left;
            }

            Condition unary() {
                if (accept("!")) return [a = unary()](const Marking &m) { return !a(m); };
                if (accept("(")) {
                    Condition inside {disjunction()};
                    if (!accept(")")) fail("')' expected");
                    return inside;
                }
                return comparison();
            }

            Condition comparison() {
                const std::string name {word()};
                if (name.empty()) fail("place expected");
                if (name == "true") return [](const Marking &) { return true; };
                const int index {m_place_index(name)};
                if (index < 0) fail("unknown place '" + name + "'");
                const auto place {static_cast<size_t>(index)};
                // Two-character operators first
                if (accept("==")) return [place, v = number()](const Marking &m) { return m.getTokens(place) == v; };
                if (accept("!=")) return [place, v = number()](const Marking &m) { return m.getTokens(place) != v; };
                if (accept("<=")) return [place, v = number()](const Marking &m) { return m.getTokens(place) <= v; };
                if (accept(">=")) return [place, v = number()](const Marking &m) { return m.getTokens(place) >= v; };
                if (accept("<")) return [place, v = number()](const Marking &m) { return m.getTokens(place) < v; };
                if (accept(">")) return [place, v = number()](const Marking &m) { return m.getTokens(place) > v; };
                return [place](const Marking &m) { return m.getTokens(place) >= 1; };
            }

            uint32_t number() {
                const std::string text {word()};
                if (text.empty() || text.size() > 9 || text.find_first_not_of("0123456789") != std::string::npos) {
                    fail("number expected");
                }
                return static_cast<uint32_t>(std::stoul(text));
            }

            const std::string &m_text;
            const std::function<int(const std::string &)> &m_place_index;
            size_t m_pos {};
        };
    }

    Condition parseCondition(const std::string &text, const std::function<int(const std::string &)> &place_index) {
        return Parser(text, place_index).parse();
    }
}
