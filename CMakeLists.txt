cmake_minimum_required(VERSION 3.8)
project(robochief_nav2_plugins)

find_package(ament_cmake REQUIRED)
set(deps rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_costmap_2d nav2_util
         nav_msgs geometry_msgs tf2 tf2_ros)
foreach(d ${deps})
  find_package(${d} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED src/se2_path_tracker.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME} ${deps})
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_package()
