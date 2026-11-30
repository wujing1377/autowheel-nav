cmake_minimum_required(VERSION 3.8)
project(autowheel_perception)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)

add_executable(pointcloud_filter src/pointcloud_filter.cpp)
target_include_directories(pointcloud_filter PRIVATE include ${PCL_INCLUDE_DIRS})
target_link_libraries(pointcloud_filter ${PCL_LIBRARIES})
ament_target_dependencies(
  pointcloud_filter rclcpp sensor_msgs diagnostic_msgs tf2 tf2_ros tf2_sensor_msgs pcl_conversions)

install(DIRECTORY include/
  DESTINATION include)

install(TARGETS pointcloud_filter
  RUNTIME DESTINATION lib/${PROJECT_NAME})

ament_package()
