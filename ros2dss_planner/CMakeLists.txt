cmake_minimum_required(VERSION 3.16)
project(ros2dss_planner)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ros2dss_planner_msgs REQUIRED)

# Planning, without ROS. core/dss comes from ros2dss
add_library(planner_core STATIC core/Automaton.cpp core/Condition.cpp core/Optimizer.cpp core/Planner.cpp core/RobotModule.cpp
        core/dss/LocalGraph.cpp core/dss/Marking.cpp core/dss/SCC.cpp)
target_include_directories(planner_core PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/core> $<INSTALL_INTERFACE:include/${PROJECT_NAME}/core>)
set_target_properties(planner_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The LTL goals require Spot (https://spot.lre.epita.fr), as in ros2dss
find_library(SPOT_LIBRARY spot)
find_library(BDDX_LIBRARY bddx)
find_path(SPOT_INCLUDE_DIR spot/twa/twa.hh)
if(SPOT_LIBRARY AND BDDX_LIBRARY AND SPOT_INCLUDE_DIR)
  message(STATUS "Spot found: LTL goals and patrols enabled")
  target_compile_definitions(planner_core PUBLIC DSS_WITH_SPOT)
  target_include_directories(planner_core SYSTEM PUBLIC ${SPOT_INCLUDE_DIR})
  target_link_libraries(planner_core PUBLIC ${SPOT_LIBRARY} ${BDDX_LIBRARY})
else()
  message(WARNING "Spot not found: LTL goals and patrols disabled")
endif()

# Base class of the performers, for the other packages
add_library(action_performer SHARED src/action_performer.cpp)
target_include_directories(action_performer PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
ament_target_dependencies(action_performer PUBLIC rclcpp rclcpp_action ros2dss_planner_msgs)

add_executable(robot_node src/robot_node.cpp)
target_link_libraries(robot_node PRIVATE planner_core action_performer)
add_executable(coordinator_node src/coordinator_node.cpp)
target_link_libraries(coordinator_node PRIVATE planner_core)
ament_target_dependencies(coordinator_node PUBLIC rclcpp rclcpp_action ros2dss_planner_msgs)
add_executable(example_performer src/example_performer.cpp)
target_link_libraries(example_performer PRIVATE action_performer)
add_executable(dss_plan src/dss_plan.cpp)
target_link_libraries(dss_plan PRIVATE planner_core)

install(TARGETS action_performer planner_core EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
install(DIRECTORY core/ DESTINATION include/${PROJECT_NAME}/core FILES_MATCHING PATTERN "*.h")
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS robot_node coordinator_node example_performer dss_plan DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/mission DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch examples DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core planner_core)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_action ros2dss_planner_msgs)
ament_package()
