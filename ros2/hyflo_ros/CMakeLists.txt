cmake_minimum_required(VERSION 3.8)
project(hyflo_ros LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(HYFLO_NATIVE "Compile the HyFLO core with -march=native (build on the target machine)" ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# The HyFLO core library lives two levels up (hyflo/src, hyflo/include).
# REALPATH resolves a symlinked package (ros2_ws/src/hyflo_ros -> hyflo/ros2/hyflo_ros).
get_filename_component(_hyflo_pkg_dir "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(_hyflo_default_core "${_hyflo_pkg_dir}/../.." ABSOLUTE)
set(HYFLO_CORE_DIR "${_hyflo_default_core}" CACHE PATH "Root of the HyFLO core sources (contains include/ and src/)")
if(NOT EXISTS "${HYFLO_CORE_DIR}/include/hyflo/odometry.hpp")
  message(FATAL_ERROR
    "HyFLO core not found at ${HYFLO_CORE_DIR}. Symlink this package from the HyFLO repository "
    "or pass --cmake-args -DHYFLO_CORE_DIR=/path/to/hyflo")
endif()

add_library(hyflo_core STATIC
  ${HYFLO_CORE_DIR}/src/degeneracy.cpp
  ${HYFLO_CORE_DIR}/src/local_map.cpp
  ${HYFLO_CORE_DIR}/src/motion_prior.cpp
  ${HYFLO_CORE_DIR}/src/odometry.cpp
  ${HYFLO_CORE_DIR}/src/preprocess.cpp
  ${HYFLO_CORE_DIR}/src/range_flow.cpp
  ${HYFLO_CORE_DIR}/src/registration.cpp)
target_include_directories(hyflo_core PUBLIC ${HYFLO_CORE_DIR}/include)
set_target_properties(hyflo_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(hyflo_core PRIVATE -Wall -Wextra)
if(HYFLO_NATIVE)
  target_compile_options(hyflo_core PRIVATE -march=native)
endif()

add_executable(hyflo_node src/hyflo_node.cpp)
target_compile_options(hyflo_node PRIVATE -Wall -Wextra)
target_link_libraries(hyflo_node hyflo_core)
ament_target_dependencies(hyflo_node
  rclcpp sensor_msgs nav_msgs geometry_msgs diagnostic_msgs std_srvs tf2 tf2_ros)

install(TARGETS hyflo_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/odom_logger.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
