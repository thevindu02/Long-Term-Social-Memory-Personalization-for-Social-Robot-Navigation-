cmake_minimum_required(VERSION 3.8)
project(social_nav_env)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(hunav_msgs REQUIRED)

include_directories(include)

add_library(proxemic_layer SHARED
  src/proxemic_layer.cpp
)
ament_target_dependencies(proxemic_layer
  rclcpp
  rclcpp_lifecycle
  std_msgs
  geometry_msgs
  nav2_costmap_2d
  nav2_util
  pluginlib
  tf2
  tf2_ros
  tf2_geometry_msgs
  hunav_msgs
)

pluginlib_export_plugin_description_file(nav2_costmap_2d proxemic_layer_plugin.xml)

install(TARGETS proxemic_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(PROGRAMS
  scripts/proxemic_speed_governor.py
  scripts/reaction_environment_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  worlds
  maps
  config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES proxemic_layer_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(proxemic_layer)
ament_package()
