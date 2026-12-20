#ifndef ROS2DSS_PLANNER_GUI_NET_LAYOUT_H
#define ROS2DSS_PLANNER_GUI_NET_LAYOUT_H

#include <vector>
#include "RobotModule.h"

namespace gui {
    struct Point {
        double x {}, y {};
    };

    // Positions of the nodes of a net: columns from the left in the order the net can reach them from its initial marking
    struct NetLayout {
        std::vector<Point> places, transitions;
    };
    NetLayout layoutNet(const dss::RobotModule &module);
}
#endif
