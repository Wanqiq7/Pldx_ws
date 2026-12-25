cmake_minimum_required(VERSION 3.8)
project(minco_planner)

if(CMAKE_COMPILER_ID MATCHES "Clang|GNU")
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF) # 禁用编译器扩展
  add_compile_options(-Wall -Wextra -Wpedantic)
  set(CMAKE_BUILD_TYPE "Release")
  # Jazzy/GCC 13 diagnoses additional legacy warnings (shadowing and Eigen
  # null-dereference heuristics); keep warnings enabled without making them
  # fatal so the planner remains buildable on the supported toolchain.
  add_compile_options(
    -Wno-error
    -Wno-error=shadow
    -Wno-error=null-dereference
    -Wno-error=maybe-uninitialized
    -Wno-error=unused-variable
    -Wno-error=unused-parameter)
endif()

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ros_interfaces REQUIRED)
find_package(rog_map REQUIRED)
find_package(dbscan_cluster REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenMP REQUIRED)

set(library_name minco_planner)

file(GLOB UTILS_SOURCES "src/utils/*.cpp")
set(SMAC_SEARCH_SOURCES
  src/smac_search/smac_planner_2d_simple.cpp
)
set(MINCO_CORE_SOURCES
  src/minco_core/astar.cpp
  src/minco_core/components/dynamic_guard.cpp
  src/minco_core/components/dynamic_planning.cpp
  src/minco_core/corridor_generator.cpp
  src/minco_core/static_prior_costmap.cpp
  src/minco_core/components/global_path_searcher.cpp
  src/minco_core/components/local_path_processor.cpp
  src/minco_core/components/map_query_adapters.cpp
  src/minco_core/components/planner_mode_context.cpp
  src/minco_core/components/recovery_behaivor.cpp
  src/minco_core/components/terrain_profile.cpp
  src/minco_core/components/trajectory_safety_checker.cpp
  src/minco_core/components/velocity_field.cpp
  src/minco_core/minco_fsm.cpp
  src/minco_core/minco_planner.cpp
  src/minco_core/minco_utils.cpp
  src/minco_core/visualizer.cpp
  src/performance/planner_performance_monitor.cpp
)
file(GLOB TRAJ_OPT_SOURCES "src/traj_opt/*.cpp")

add_library(${library_name} SHARED
  ${UTILS_SOURCES}
  ${SMAC_SEARCH_SOURCES}
  ${MINCO_CORE_SOURCES}
  ${TRAJ_OPT_SOURCES}
)

target_compile_definitions(${library_name}
PUBLIC
  ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/"
  ORIGIN_AT_CORNER
  USE_ROS2
)

target_compile_options(${library_name}
PRIVATE
  -Wno-error
  -Wno-error=shadow
  -Wno-error=null-dereference
  -Wno-error=maybe-uninitialized
  -Wno-error=unused-parameter
  -Wno-error=unused-function
  -Wno-error=ignored-qualifiers
)

target_include_directories(${library_name} 
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
PRIVATE
  ${EIGEN3_INCLUDE_DIR}
)

ament_target_dependencies(${library_name}
  builtin_interfaces
  geometry_msgs
  std_msgs
  visualization_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  rclcpp_lifecycle
  tf2_geometry_msgs
  tf2_ros
  ros_interfaces
  rog_map
  dbscan_cluster
)

target_link_libraries(${library_name}
  OpenMP::OpenMP_CXX
  yaml-cpp
)

install(TARGETS ${library_name}
  EXPORT ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(${library_name})
ament_export_dependencies(
  geometry_msgs
  std_msgs
  visualization_msgs
  nav_msgs
  rclcpp
  rclcpp_lifecycle
  rcl_interfaces
  tf2_geometry_msgs
  tf2_ros
  ros_interfaces
  rog_map
  dbscan_cluster
)
ament_export_targets(${library_name})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dynamic_guard test/test_dynamic_guard.cpp)
  target_link_libraries(test_dynamic_guard ${library_name})
  ament_add_gtest(test_dynamic_risk test/test_dynamic_risk.cpp)
  target_link_libraries(test_dynamic_risk ${library_name})
  ament_add_gtest(chassis_input_test test/chassis_input_test.cpp)
  target_link_libraries(chassis_input_test ${library_name})
  ament_add_gtest(test_goal_deduplication test/test_goal_deduplication.cpp)
  target_link_libraries(test_goal_deduplication ${library_name})
  ament_add_gtest(test_reference_clearance test/test_reference_clearance.cpp)
  target_link_libraries(test_reference_clearance ${library_name})
  ament_add_gtest(test_path_geometry test/test_path_geometry.cpp)
  target_link_libraries(test_path_geometry ${library_name})
  ament_add_gtest(test_planning_budget test/test_planning_budget.cpp)
  target_link_libraries(test_planning_budget ${library_name})
  ament_add_gtest(test_route_cost test/test_route_cost.cpp)
  target_link_libraries(test_route_cost ${library_name})
  ament_add_gtest(test_static_prior_costmap test/test_static_prior_costmap.cpp)
  target_link_libraries(test_static_prior_costmap ${library_name})
  ament_add_gtest(test_velocity_field test/test_velocity_field.cpp)
  target_link_libraries(test_velocity_field ${library_name})
endif()

ament_package()
