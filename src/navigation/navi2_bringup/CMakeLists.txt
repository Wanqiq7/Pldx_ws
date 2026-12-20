cmake_minimum_required(VERSION 3.8)
project(navi2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  add_compile_options(-Wall -Wextra -Wpedantic)
  set(CMAKE_BUILD_TYPE "Release")
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(minco_controller REQUIRED)
find_package(minco_planner REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(ros_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(nav_executor_core SHARED
  src/nav_executor_node.cpp
)
target_include_directories(nav_executor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(nav_executor_core
  geometry_msgs
  lifecycle_msgs
  minco_controller
  minco_planner
  nav_msgs
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  ros_interfaces
  std_msgs
  tf2_geometry_msgs
  tf2_ros
)

add_executable(nav_executor src/nav_executor_main.cpp)
target_link_libraries(nav_executor nav_executor_core)
ament_target_dependencies(nav_executor
  lifecycle_msgs
  rclcpp
)

add_executable(prior_map_server src/prior_map_server_main.cpp)
ament_target_dependencies(prior_map_server
  minco_planner
  nav_msgs
  rclcpp
  ros_interfaces
)

install(TARGETS nav_executor_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS nav_executor prior_map_server
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_progress_checker test/test_progress_checker.cpp)
  target_include_directories(test_progress_checker PRIVATE include)
  ament_target_dependencies(test_progress_checker
    geometry_msgs rclcpp rclcpp_lifecycle)
  target_compile_definitions(test_progress_checker PRIVATE
    NAVIGATION_PARAMS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/params/sentry1.yaml")

  ament_add_gtest(test_nav_executor test/test_nav_executor.cpp)
  target_link_libraries(test_nav_executor nav_executor_core)
  target_compile_definitions(test_nav_executor PRIVATE
    DEFAULT_PRIOR_MAP="${CMAKE_CURRENT_SOURCE_DIR}/maps/2026/output.yaml")
  ament_target_dependencies(test_nav_executor
    geometry_msgs lifecycle_msgs nav_msgs rclcpp rclcpp_action rclcpp_lifecycle ros_interfaces tf2_ros)
endif()

install(DIRECTORY launch maps config params
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
