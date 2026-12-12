cmake_minimum_required(VERSION 3.8)
project(robochief_nav2_plugins)

find_package(ament_cmake REQUIRED)
set(deps rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_costmap_2d nav2_util
         nav_msgs geometry_msgs sensor_msgs tf2 tf2_ros tf2_geometry_msgs
         nav2_msgs rclcpp_action behaviortree_cpp_v3)
foreach(d ${deps})
  find_package(${d} REQUIRED)
endforeach()

# Timed trajectories (port of robochief_ros2_control's path_trajectory.py) + exact distance field.
add_library(trajectory_core STATIC src/trajectory.cpp src/distance_field.cpp src/coverage.cpp
            src/swerve.cpp)
set_target_properties(trajectory_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(trajectory_core PUBLIC include)
target_compile_features(trajectory_core PUBLIC cxx_std_17)

add_library(${PROJECT_NAME} SHARED src/se2_path_tracker.cpp src/trajectory_controller.cpp
            src/spline_planner.cpp src/vicon_layer.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} trajectory_core)
ament_target_dependencies(${PROJECT_NAME} ${deps})
pluginlib_export_plugin_description_file(nav2_core plugins.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

# C++ trajectory vs path_trajectory.py: lib/robochief_nav2_plugins/compare_python.py <trajectory_dump>
add_executable(trajectory_dump test/trajectory_dump.cpp)
target_link_libraries(trajectory_dump trajectory_core)

# BT nodes for docking: list robochief_docking_bt_nodes in bt_navigator's plugin_lib_names
add_library(robochief_docking_bt_nodes SHARED src/docking_bt_nodes.cpp)
target_compile_definitions(robochief_docking_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(robochief_docking_bt_nodes ${deps})

install(TARGETS ${PROJECT_NAME} robochief_docking_bt_nodes
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
# Coverage navigation node (polygon from clicked points, boustrophedon from a start pose)
add_executable(coverage_server src/coverage_server.cpp)
target_link_libraries(coverage_server trajectory_core)
ament_target_dependencies(coverage_server rclcpp rclcpp_action nav2_msgs nav_msgs geometry_msgs)
add_executable(coverage_test test/coverage_test.cpp)
target_link_libraries(coverage_test trajectory_core)
add_executable(swerve_test test/swerve_test.cpp)
target_link_libraries(swerve_test trajectory_core)
add_executable(trajectory_test test/trajectory_test.cpp)
target_link_libraries(trajectory_test trajectory_core)

install(TARGETS trajectory_dump coverage_server coverage_test swerve_test trajectory_test DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS test/compare_python.py DESTINATION lib/${PROJECT_NAME})

ament_package()
