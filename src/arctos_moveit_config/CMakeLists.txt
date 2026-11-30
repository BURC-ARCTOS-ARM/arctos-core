cmake_minimum_required(VERSION 3.10)
project(arctos_moveit_config)

find_package(ament_cmake REQUIRED)

# Install MoveIt 2 configuration and launch files
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
