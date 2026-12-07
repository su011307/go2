cmake_minimum_required(VERSION 3.16)
project(go2_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(scan_planner_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Vendored unitree_sdk2: prebuilt static lib + bundled CycloneDDS (ddsc/ddscxx).
# Built as part of this package, no system installation required.
set(BUILD_EXAMPLES OFF CACHE BOOL "Build unitree_sdk2 examples" FORCE)
add_subdirectory(third_party/unitree_sdk2)

add_executable(tf_odom_bridge_node src/tf_odom_bridge_node.cpp)
ament_target_dependencies(tf_odom_bridge_node rclcpp geometry_msgs nav_msgs tf2 tf2_ros)

add_executable(sensor_input_bridge_node src/sensor_input_bridge_node.cpp)
ament_target_dependencies(sensor_input_bridge_node rclcpp sensor_msgs livox_ros_driver2)

add_executable(go2_cmd_vel_bridge_node src/go2_cmd_vel_bridge_node.cpp)
ament_target_dependencies(go2_cmd_vel_bridge_node rclcpp geometry_msgs std_msgs std_srvs)
target_link_libraries(go2_cmd_vel_bridge_node unitree_sdk2)

add_executable(go2_trajectory_controller src/go2_trajectory_controller.cpp)
ament_target_dependencies(go2_trajectory_controller
  rclcpp geometry_msgs nav_msgs std_msgs tf2 tf2_geometry_msgs bspline_opt scan_planner_msgs)
target_link_libraries(go2_trajectory_controller Eigen3::Eigen)

install(TARGETS
  tf_odom_bridge_node
  sensor_input_bridge_node
  go2_cmd_vel_bridge_node
  go2_trajectory_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/sensor_input_bridge.py scripts/planning_input_bridge.py
  scripts/go2_keyboard.py scripts/stream_ros2.py scripts/local_viewer.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/wire.py DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE-SCAN-Planner NOTICE-SCAN-Planner DESTINATION share/${PROJECT_NAME})

ament_package()
