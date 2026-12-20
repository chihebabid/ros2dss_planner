#ifndef ROS2DSS_PLANNER_CONDITION_H
#define ROS2DSS_PLANNER_CONDITION_H

#include <cstdint>
#include <functional>
#include <string>
#include "dss/Marking.h"

namespace dss {
    using Condition = std::function<bool(const Marking &)>;

    /*
     * Parses a condition on a marking: comparisons "place op number" (op: == != < <= > >=) or bare places (p means
     * p >= 1), "true", combined with !, &&, || and parentheses. An empty text is always true.
     * place_index returns the index of a place, -1 if it is unknown.
     * @throws std::invalid_argument if the text is not a condition
     */
    Condition parseCondition(const std::string &text, const std::function<int(const std::string &)> &place_index);
}
#endif
