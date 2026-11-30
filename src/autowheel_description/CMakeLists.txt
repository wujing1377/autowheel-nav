cmake_minimum_required(VERSION 3.8)
project(autowheel_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY models/wheelchair/meshes
  DESTINATION share/${PROJECT_NAME}/models/wheelchair
)
install(FILES models/wheelchair/dimensions.json
  DESTINATION share/${PROJECT_NAME}/models/wheelchair
)

ament_package()
