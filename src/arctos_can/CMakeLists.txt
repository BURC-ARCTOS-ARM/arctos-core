cmake_minimum_required(VERSION 3.16)
project(arctos_can LANGUAGES CXX)
find_package(ament_cmake REQUIRED)

add_library(arctos_can SHARED src/socketcan_transport.cpp src/udp_can.cpp src/wire.cpp)
target_compile_features(arctos_can PUBLIC cxx_std_20)
set_target_properties(arctos_can PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(arctos_can PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(arctos_can PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
install(TARGETS arctos_can EXPORT arctos_can_targets LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(arctos_can_targets HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(Threads REQUIRED)
    ament_add_gtest(test_wire test/test_wire.cpp)
    target_link_libraries(test_wire arctos_can)
    ament_add_gtest(test_udp_can test/test_udp_can.cpp)
    target_link_libraries(test_udp_can arctos_can Threads::Threads)
    add_executable(virtual_can_test_peer test/test_peer.cpp)
    target_link_libraries(virtual_can_test_peer PRIVATE arctos_can)
endif()

ament_package()
