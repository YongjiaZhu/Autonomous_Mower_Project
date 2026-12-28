cmake_minimum_required(VERSION 3.16)
project(mower_pnc_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(mower_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)

add_executable(mower_pnc_lifecycle_node src/mower_pnc_lifecycle_node.cpp)
ament_target_dependencies(mower_pnc_lifecycle_node
  ament_index_cpp
  mower_core
  rclcpp
  rclcpp_lifecycle
  lifecycle_msgs
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  message_filters
  behaviortree_cpp_v3
)

add_executable(run_enterprise_benchmarks src/run_enterprise_benchmarks.cpp)
ament_target_dependencies(run_enterprise_benchmarks mower_core)
target_compile_definitions(run_enterprise_benchmarks PRIVATE
  MOWER_WS_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../.."
)

add_executable(run_planning_suite_benchmarks src/run_planning_suite_benchmarks.cpp)
ament_target_dependencies(run_planning_suite_benchmarks mower_core)
target_compile_definitions(run_planning_suite_benchmarks PRIVATE
  MOWER_WS_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../.."
)

install(TARGETS
  mower_pnc_lifecycle_node
  run_enterprise_benchmarks
  run_planning_suite_benchmarks
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
