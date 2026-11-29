cmake_minimum_required(VERSION 3.16)
project(arctos_cpp LANGUAGES CXX)

# Language standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Compiler diagnostics
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(
        -Wall
        -Wextra
        -Wpedantic
    )
endif()

# ROS dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# Pure application logic
add_library(heartbeat_monitor_service STATIC
    src/services/heartbeat_monitor.cpp
)

target_include_directories(heartbeat_monitor_service PUBLIC
    include
)

# Application executable
add_executable(heartbeat_monitor
    src/main.cpp
    src/application.cpp
    src/composition.cpp
    src/nodes/heartbeat_monitor.cpp
)

target_include_directories(heartbeat_monitor PRIVATE
    include
)

target_link_libraries(heartbeat_monitor PRIVATE
    heartbeat_monitor_service
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
)

# ROS executable installation
install(
    TARGETS heartbeat_monitor
    DESTINATION lib/${PROJECT_NAME}
)

# Automated tests
if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)

    ament_add_gtest(
        test_heartbeat_monitor
        test/test_heartbeat_monitor.cpp
    )

    target_link_libraries(
        test_heartbeat_monitor
        heartbeat_monitor_service
    )
endif()

ament_package()