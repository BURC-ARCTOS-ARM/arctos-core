# ============================================================
# TITLE: arctos — Robot description package
# DESCRIPTION: Package robot description and model assets
# AUTHOR: Cole H. Shaigec
# MAINTAINERS: Boston University Robotics Club
# ============================================================

cmake_minimum_required(VERSION 3.16)

project(arctos_description LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

# Install robot description assets into the ROS package
# share directory.
#
# Downstream applications should resolve these assets
# through the ROS package index rather than hardcoded
# paths into the source repository.
install(
    DIRECTORY
        urdf
        meshes
        rviz
        launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN ".gitkeep" EXCLUDE
)

ament_package()