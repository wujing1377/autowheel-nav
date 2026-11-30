cmake_minimum_required(VERSION 3.8)
project(autowheel_kinematic_sim)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)

add_executable(kinematic_sim_node src/kinematic_sim_node.cpp)
target_compile_options(kinematic_sim_node PRIVATE -O3)
target_include_directories(kinematic_sim_node PRIVATE ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(kinematic_sim_node ${PCL_LIBRARIES})
ament_target_dependencies(
  kinematic_sim_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  pcl_conversions
)

install(TARGETS kinematic_sim_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
