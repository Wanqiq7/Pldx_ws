cmake_minimum_required(VERSION 3.8)
project(ros_interfaces)

if(CMAKE_COMPILER_ID MATCHES "Clang|GNU")
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF) # 禁用编译器扩展
  add_compile_options(-Wall -Wextra -Wpedantic)
  set(CMAKE_BUILD_TYPE "Release")
  add_compile_options(-Werror)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Find required packages
find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Declare ROS2 message, service, and action files
set(idl_files
  "msg/DynamicObstacle.idl"
  "msg/DynamicObstacleArray.idl"
  "msg/PositionCommand.idl"
  "msg/MpcPositionCommand.idl"
  "msg/Behavior.idl"
  "msg/EnemyRobotStatus.idl"
  "msg/RadarInfo.idl"
  "msg/AllyRobotStatus.idl"
  "msg/TeamInformation.idl"
  "msg/GameInfo.idl"
  "msg/SentryInfoOffline.idl"
  "msg/SentryInfoOnline.idl"
  "msg/ChassisCommand.idl"
  "msg/YawJointState.idl"
  "msg/LioSession.msg"
  "msg/GuardedCommand.msg"
  "msg/MissedWaypoint.msg"
  "msg/SpeedLimit.msg"
)

set(srv_files
  "srv/ResetLioFrontend.srv"
  "srv/InjectLioDrift.srv"
  "srv/LoadMap.srv"
)

set(action_files
  "action/NavigateToPose.action"
  "action/NavigateThroughPoses.action"
  "action/FollowWaypoints.action"
)

# Generate interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  ${idl_files}
  ${srv_files}
  ${action_files}
  DEPENDENCIES action_msgs builtin_interfaces std_msgs geometry_msgs nav_msgs sensor_msgs
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_dependencies(nav_msgs tf2_geometry_msgs)

# Export dependencies
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dynamic_execution test/test_dynamic_execution.cpp)
  target_include_directories(test_dynamic_execution PRIVATE include)
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

  target_link_libraries(test_dynamic_execution "${cpp_typesupport_target}")

  ament_add_gtest(test_chassis_odometry test/test_chassis_odometry.cpp)
  target_include_directories(test_chassis_odometry PRIVATE include)
  ament_target_dependencies(test_chassis_odometry nav_msgs tf2_geometry_msgs)

  ament_add_gtest(test_reset_transaction_cache test/test_reset_transaction_cache.cpp)
  target_include_directories(test_reset_transaction_cache PRIVATE include)
  target_link_libraries(test_reset_transaction_cache "${cpp_typesupport_target}")
endif()

ament_package()
