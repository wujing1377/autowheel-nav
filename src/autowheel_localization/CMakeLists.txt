cmake_minimum_required(VERSION 3.8)
project(autowheel_localization)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
set(CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/autoware_core)
set(EKF_DIR ${CORE_DIR}/localization/autoware_ekf_localizer/src)
set(KALMAN_DIR ${CORE_DIR}/common/autoware_kalman_filter)
add_executable(core_ekf_node
  src/core_ekf_node.cpp
  ${EKF_DIR}/utils/state_transition.cpp
  ${EKF_DIR}/utils/mahalanobis.cpp
  ${KALMAN_DIR}/src/kalman_filter.cpp
  ${KALMAN_DIR}/src/time_delay_kalman_filter.cpp)
target_include_directories(core_ekf_node PRIVATE ${EKF_DIR} ${KALMAN_DIR}/include)
target_link_libraries(core_ekf_node Eigen3::Eigen)
ament_target_dependencies(core_ekf_node rclcpp sensor_msgs geometry_msgs nav_msgs diagnostic_msgs tf2_ros)
install(TARGETS core_ekf_node DESTINATION lib/${PROJECT_NAME})
ament_package()
