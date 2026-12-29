cmake_minimum_required(VERSION 3.10)
project(hyflo VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(HYFLO_BUILD_TESTS "Build unit tests" ON)
option(HYFLO_BUILD_TOOLS "Build the simulator evaluation and log runner" ON)
option(HYFLO_NATIVE "Optimize for the build machine (-march=native)" ON)

add_library(hyflo
  src/degeneracy.cpp
  src/local_map.cpp
  src/motion_prior.cpp
  src/odometry.cpp
  src/preprocess.cpp
  src/range_flow.cpp
  src/registration.cpp)
target_include_directories(hyflo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(hyflo PRIVATE -Wall -Wextra)
if(HYFLO_NATIVE)
  target_compile_options(hyflo PRIVATE -march=native)
endif()

if(HYFLO_BUILD_TESTS OR HYFLO_BUILD_TOOLS)
  add_library(hyflo_sim sim/simulator.cpp)
  target_include_directories(hyflo_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/sim)
  target_link_libraries(hyflo_sim PUBLIC hyflo)
endif()

if(HYFLO_BUILD_TESTS)
  enable_testing()
  add_executable(hyflo_tests tests/test_main.cpp tests/test_math.cpp tests/test_modules.cpp tests/test_robust_prior.cpp)
  target_link_libraries(hyflo_tests PRIVATE hyflo_sim)
  add_test(NAME hyflo_tests COMMAND hyflo_tests)
endif()

if(HYFLO_BUILD_TOOLS)
  add_executable(hyflo_sim_eval tools/sim_eval.cpp)
  target_link_libraries(hyflo_sim_eval PRIVATE hyflo_sim)
  add_executable(hyflo_sim_dump tools/sim_dump.cpp)
  target_link_libraries(hyflo_sim_dump PRIVATE hyflo_sim)
  add_executable(hyflo_run tools/run_log.cpp)
  target_link_libraries(hyflo_run PRIVATE hyflo)
endif()

install(TARGETS hyflo ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
