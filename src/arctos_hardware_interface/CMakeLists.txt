cmake_minimum_required(VERSION 3.16)
project(arctos_hardware_interface)

# Enable strict compiler warnings for GCC and Clang
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(arctos_can REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# Build the standalone MKS CAN protocol codec library
add_library(mks_can_protocol SHARED
  src/mks_can_protocol.cpp
  src/mks_client.cpp
)
target_compile_features(mks_can_protocol PUBLIC cxx_std_20)
target_include_directories(mks_can_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(mks_can_protocol PUBLIC arctos_can::arctos_can)

# Build the ros2_control SystemInterface plugin library
add_library(${PROJECT_NAME} SHARED
  src/arctos_system_interface.cpp
  src/transport_configuration.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  mks_can_protocol
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
)

# Export the pluginlib description file so controller_manager can discover ArctosInterface
pluginlib_export_plugin_description_file(hardware_interface arctos_hardware_interface.xml)

# Install library targets and public headers
install(
  TARGETS mks_can_protocol ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

# Export headers, libraries, and dependencies for downstream ROS 2 packages
ament_export_include_directories(include)
ament_export_libraries(mks_can_protocol ${PROJECT_NAME})
ament_export_dependencies(arctos_can hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mks test/test_mks.cpp)
  target_link_libraries(test_mks mks_can_protocol)
  add_executable(mks_udp_probe test/mks_udp_probe.cpp)
  target_link_libraries(mks_udp_probe PRIVATE mks_can_protocol ${PROJECT_NAME})
endif()

ament_package()
