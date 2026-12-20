cmake_minimum_required(VERSION 3.5)
project(icp_relocalization)

if(CMAKE_COMPILER_ID MATCHES "Clang|GNU")
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF) # 禁用编译器扩展
  add_compile_options(-Wall -Wextra -Wpedantic)
  set(CMAKE_BUILD_TYPE "Release")
  add_compile_options(-Werror)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ros_interfaces REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_path(NANOFLANN_INCLUDE_DIR nanoflann.hpp REQUIRED)

include_directories(${OpenMP_INCLUDE_DIRS})
include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${NANOFLANN_INCLUDE_DIR})

include_directories(include)

# V2 Localization Backend Core Library (non-ROS)
add_library(localization_backend_core
  src/se3_math.cpp
  src/scan_context.cpp
  src/point_to_plane_registration.cpp
  src/pose_filter.cpp
  src/localization_state_machine.cpp
  src/global_relocalizer.cpp
  src/frame_history.cpp
)
target_include_directories(localization_backend_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${NANOFLANN_INCLUDE_DIR}
)
target_link_libraries(localization_backend_core
  ${PCL_LIBRARIES}
  ${EIGEN3_LIBRARIES}
  OpenMP::OpenMP_CXX
)

# GICP Filter Library (legacy compatibility)
add_library(gicp_filter src/gicp_filter.cpp)
target_include_directories(gicp_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(gicp_filter
  ${PCL_LIBRARIES}
  ${EIGEN3_LIBRARIES}
  OpenMP::OpenMP_CXX
)

# Independent Localization Backend Executable (ROS Wrapper)
add_executable(gicp_node src/gicp_node.cpp src/gicp_ros_interface.cpp src/gicp_utils.cpp)
ament_target_dependencies(gicp_node
  rclcpp
  std_srvs
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  tf2_eigen
  pcl_conversions
  ros_interfaces
)
target_link_libraries(gicp_node localization_backend_core gicp_filter)

add_executable(pcd_sanitize_tool src/pcd_sanitize_tool.cpp)
target_link_libraries(pcd_sanitize_tool ${PCL_LIBRARIES})

# Install launch config files
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Install nodes
install(
  TARGETS
    gicp_node
    pcd_sanitize_tool
  DESTINATION lib/${PROJECT_NAME}
)

# Install the libraries
install(
  TARGETS localization_backend_core gicp_filter
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(
    DIRECTORY include/
    DESTINATION include
)


if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gicp_tf test/test_gicp_tf.cpp src/gicp_utils.cpp)
  ament_target_dependencies(test_gicp_tf rclcpp sensor_msgs nav_msgs geometry_msgs
    tf2_ros tf2_eigen pcl_conversions)
  target_link_libraries(test_gicp_tf gicp_filter)

  ament_add_gtest(test_localization_v2 test/test_localization_v2.cpp)
  target_link_libraries(test_localization_v2 localization_backend_core)
endif()

ament_package()
