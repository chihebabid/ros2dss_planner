cmake_minimum_required(VERSION 3.16)
project(ros2dss_planner_gazebo NONE)
find_package(ament_cmake REQUIRED)
# Only data: Gazebo and Nav2 are needed to run the demo, not to build the workspace
install(DIRECTORY config launch maps models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/assembly_cell_scene.py DESTINATION lib/${PROJECT_NAME})
ament_package()
