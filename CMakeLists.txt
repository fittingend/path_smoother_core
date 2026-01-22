cmake_minimum_required(VERSION 3.14)
project(path_smoother_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

add_library(path_smoother_core
  src/core_elastic_band.cpp
  src/core_elastic_band_smoother.cpp
  src/core_replan_checker.cpp
  src/core_trajectory_utils.cpp
)

target_include_directories(path_smoother_core
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(path_smoother_core
  PUBLIC
    Eigen3::Eigen
)

add_executable(test_path_smoother_core
  src/main_path_smoother_test.cpp
)

target_link_libraries(test_path_smoother_core
  PRIVATE
    path_smoother_core
)

add_executable(path_smoother_scenario2_test
  tools/run_scenario2_from_csv.cpp
)

target_link_libraries(path_smoother_scenario2_test
  PRIVATE
    path_smoother_core
)
