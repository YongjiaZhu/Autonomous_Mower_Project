cmake_minimum_required(VERSION 3.16)
project(mower_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp QUIET)

add_library(${PROJECT_NAME} SHARED
  src/grid_map.cpp
  src/astar.cpp
  src/qp_solver.cpp
  src/controllers.cpp
  src/local_planners.cpp
  src/coverage.cpp
  src/ekf_2d.cpp
  src/safety_fsm.cpp
  src/trajectory_optimizer.cpp
  src/global_planners.cpp
  src/frenet_st_planner.cpp
  src/obstacle_tracker.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)

if(osqp_FOUND)
  target_compile_definitions(${PROJECT_NAME} PUBLIC MOWER_HAS_SYSTEM_OSQP=1)
  target_link_libraries(${PROJECT_NAME} PUBLIC osqp::osqp)
endif()

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mower_core test/test_mower_core.cpp)
  target_link_libraries(test_mower_core ${PROJECT_NAME})
  target_compile_definitions(test_mower_core PRIVATE
    MOWER_WS_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )
endif()

ament_package()
