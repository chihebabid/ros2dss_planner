#include <algorithm>
#include <numeric>
#include "net_layout.h"

namespace gui {
    NetLayout layoutNet(const dss::RobotModule &module) {
        const size_t places {module.places().size()}, count {places + module.transitions().size()};
        std::vector<int> column(count, -1);
        std::vector<std::vector<size_t>> neighbours(count);
        for (size_t t {}; t < module.transitions().size(); ++t) {
            for (const auto *arcs: {&module.transitions()[t].inputs, &module.transitions()[t].outputs}) {
                for (const auto &[p, _]: *arcs) {
                    neighbours[places + t].push_back(p);
                    neighbours[p].push_back(places + t);
                }
            }
        }
        for (size_t p {}; p < places; ++p) if (module.marking().getTokens(p)) column[p] = 0;
        // A transition comes after its inputs, an output after the first transition producing it
        for (bool strict {true}; std::find(column.begin(), column.end(), -1) != column.end();) {
            std::vector<std::pair<size_t, int>> found;
            for (size_t t {}; t < module.transitions().size(); ++t) {
                if (column[places + t] >= 0) continue;
                int last {-1};
                bool all {true};
                for (const auto &[p, _]: module.transitions()[t].inputs) {
                    last = std::max(last, column[p]);
                    all = all && column[p] >= 0;
                }
                if (strict ? all : last >= 0) found.emplace_back(t, last + 1);
            }
            if (found.empty()) {
                if (strict) strict = false;
                else *std::find(column.begin(), column.end(), -1) = 0; // Not linked to what is marked
                continue;
            }
            const int first {std::min_element(found.begin(), found.end(), [](const auto &a, const auto &b) { return a.second < b.second; })->second};
            for (const auto &[t, c]: found) {
                if (c != first) continue;
                column[places + t] = c;
                for (const auto &[p, _]: module.transitions()[t].outputs) if (column[p] < 0) column[p] = c + 1;
            }
            strict = true;
        }
        // Resources consumed late (marked places such as "empty") are moved next to the transitions using them
        for (size_t p {}; p < places; ++p) {
            if (column[p] != 0 || neighbours[p].empty()) continue;
            int first {INT32_MAX};
            for (const auto t: neighbours[p]) first = std::min(first, column[t]);
            column[p] = std::max(0, first - 1);
        }

        std::vector<std::vector<size_t>> columns(static_cast<size_t>(*std::max_element(column.begin(), column.end())) + 1);
        for (size_t n {}; n < count; ++n) columns[static_cast<size_t>(column[n])].push_back(n);
        std::vector<double> y(count);
        for (const auto &nodes: columns) for (size_t i {}; i < nodes.size(); ++i) y[nodes[i]] = static_cast<double>(i) - (static_cast<double>(nodes.size()) - 1) / 2;
        // Each node is moved to the middle of its neighbours, the nodes of a column keeping a distance of 1
        for (int sweep {}; sweep < 60; ++sweep) {
            for (size_t k {}; k < columns.size(); ++k) {
                auto &nodes {columns[sweep % 2 ? columns.size() - 1 - k : k]};
                std::vector<double> wanted(count);
                for (const auto n: nodes) {
                    wanted[n] = neighbours[n].empty() ? y[n] : std::accumulate(neighbours[n].begin(), neighbours[n].end(), 0.,
                        [&y](const double sum, const size_t m) { return sum + y[m]; }) / static_cast<double>(neighbours[n].size());
                }
                std::stable_sort(nodes.begin(), nodes.end(), [&wanted](const size_t a, const size_t b) { return wanted[a] < wanted[b]; });
                for (size_t i {}; i < nodes.size(); ++i) y[nodes[i]] = i ? std::max(wanted[nodes[i]], y[nodes[i - 1]] + 1) : wanted[nodes[i]];
                double shift {}; // Centred on what was wanted
                for (const auto n: nodes) shift += wanted[n] - y[n];
                for (const auto n: nodes) y[n] += shift / static_cast<double>(nodes.size());
            }
        }
        NetLayout layout;
        for (size_t n {}; n < count; ++n) (n < places ? layout.places : layout.transitions).push_back({column[n] * 115., y[n] * 78.});
        return layout;
    }
}
