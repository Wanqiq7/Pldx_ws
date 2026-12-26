cmake_minimum_required(VERSION 3.8)
project(dbscan_cluster)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters search)

add_library(dbscan_tracking SHARED
  src/foreground_tracker.cpp
  src/dbscan_cluster.cpp
  src/kalman_tracker.cpp
)

target_link_libraries(dbscan_tracking PRIVATE ${PCL_LIBRARIES})
target_link_libraries(dbscan_tracking PUBLIC Eigen3::Eigen)
target_include_directories(dbscan_tracking PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
install(TARGETS dbscan_tracking EXPORT dbscan_tracking LIBRARY DESTINATION lib)
install(FILES include/foreground_tracker.hpp DESTINATION include/${PROJECT_NAME})
ament_export_targets(dbscan_tracking HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tracking test/test_tracking.cpp)
  target_link_libraries(test_tracking dbscan_tracking pcl_common)
endif()

ament_package()
