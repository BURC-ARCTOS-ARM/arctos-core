# ARCTOS Robot Description

This package provides directories for robot descriptions and model assets.
The starter directories are empty until project maintainers add assets.

## Directory structure

| Directory | Contents |
|-----------|----------|
| urdf/ | URDF and Xacro descriptions |
| srdf/ | Semantic robot descriptions |
| meshes/ | Visual and collision geometry |
| models/ | Alternative simulation model formats |

## Asset resolution

Robot description assets are installed by colcon into
the ROS package share directory.

Applications must resolve installed assets using the ROS
package index rather than hardcoded source directory paths.

Python applications can use:

    from ament_index_python.packages import get_package_share_directory

C++ applications can use:

    ament_index_cpp::get_package_share_directory

## Dependencies

Declare model-processing and visualization dependencies
in the package.xml of the package that requires them.

Launchpad does not mandate a simulation engine, motion
planning framework, or robot description format.

Project maintainers supply robot models and their associated configuration.