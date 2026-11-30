cmake_minimum_required(VERSION 3.8)
project(autowheel_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_library(kinematic_drive SHARED src/kinematic_drive.cpp)
target_link_libraries(kinematic_drive
  gz-sim8::gz-sim8
  gz-plugin2::register
  gz-msgs10::gz-msgs10
  gz-transport13::gz-transport13)

install(TARGETS kinematic_drive LIBRARY DESTINATION lib)
install(DIRECTORY worlds launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
