cmake_minimum_required(VERSION 3.16)
project(arctos_bringup LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

# Install system-level launch files and configuration.
install(
    DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
    PATTERN ".gitkeep" EXCLUDE
)

install(PROGRAMS scripts/joint_sweep.py DESTINATION lib/${PROJECT_NAME} RENAME joint_sweep)
install(PROGRAMS scripts/moveit_sweep.py DESTINATION lib/${PROJECT_NAME} RENAME moveit_sweep)
install(PROGRAMS scripts/pick_and_place.py DESTINATION lib/${PROJECT_NAME} RENAME pick_and_place)
install(PROGRAMS scripts/figure8_trajectory.py DESTINATION lib/${PROJECT_NAME} RENAME figure8)

ament_package()
