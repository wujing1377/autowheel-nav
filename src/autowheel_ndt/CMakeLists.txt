cmake_minimum_required(VERSION 3.8)
project(autowheel_ndt)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration)
find_package(OpenMP)

set(NDT_OMP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ndt_omp)
add_library(ndt_omp SHARED
  ${NDT_OMP_DIR}/src/pclomp/voxel_grid_covariance_omp.cpp
  ${NDT_OMP_DIR}/src/pclomp/ndt_omp.cpp)
target_include_directories(ndt_omp PUBLIC ${NDT_OMP_DIR}/include ${PCL_INCLUDE_DIRS})
target_compile_definitions(ndt_omp PRIVATE ${PCL_DEFINITIONS})
target_link_libraries(ndt_omp ${PCL_LIBRARIES})
if(OpenMP_CXX_FOUND)
  target_link_libraries(ndt_omp OpenMP::OpenMP_CXX)
endif()

set(CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/autoware_core)
set(CORE_NDT_DIR ${CORE_DIR}/localization/autoware_ndt_scan_matcher)
set(CORE_UTIL_DIR ${CORE_DIR}/localization/autoware_localization_util)
add_library(core_ndt SHARED
  src/core_ndt.cpp
  ${CORE_NDT_DIR}/src/ndt_omp/multi_voxel_grid_covariance_omp.cpp
  ${CORE_NDT_DIR}/src/ndt_omp/multigrid_ndt_omp.cpp
  ${CORE_UTIL_DIR}/src/tree_structured_parzen_estimator.cpp)
target_include_directories(core_ndt PUBLIC include ${PCL_INCLUDE_DIRS}
  PRIVATE ${CORE_NDT_DIR}/include ${CORE_UTIL_DIR}/include)
target_link_libraries(core_ndt ${PCL_LIBRARIES})
if(OpenMP_CXX_FOUND)
  target_link_libraries(core_ndt OpenMP::OpenMP_CXX)
endif()

add_executable(ndt_node src/ndt_node.cpp)
target_include_directories(ndt_node PRIVATE include ${PCL_INCLUDE_DIRS})
target_link_libraries(ndt_node ndt_omp core_ndt ${PCL_LIBRARIES})
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  foreach(target ndt_omp core_ndt ndt_node)
    target_compile_options(${target} PRIVATE -msse -msse2 -msse3 -msse4 -msse4.1 -msse4.2)
  endforeach()
endif()
ament_target_dependencies(ndt_node
  rclcpp sensor_msgs diagnostic_msgs std_msgs nav_msgs geometry_msgs std_srvs
  visualization_msgs tf2 tf2_ros pcl_conversions)

install(TARGETS ndt_node ndt_omp core_ndt
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)

ament_package()
